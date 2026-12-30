"""Grade finished trials using recorded physical truth, outside the controller process."""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent


def wrap(angle):
    return (angle + 180) % 360 - 180


def geometry(case):
    course = case["course"]
    lengths = 10 * np.array(course["walls"])
    turns = np.array(course["turns"])
    headings = np.r_[0, np.cumsum(-turns[:-1])] + case["rotation_deg"]
    radians = np.deg2rad(headings)
    tangent = np.column_stack((np.cos(radians), np.sin(radians)))
    right = np.column_stack((tangent[:, 1], -tangent[:, 0]))
    vertices = np.vstack(([0.0, 0.0], np.cumsum(tangent * lengths[:, None], axis=0)))
    if np.linalg.norm(vertices[-1]) >= 0.01:
        raise ValueError(f"Course {case['id']} is open")
    return lengths, turns, headings, tangent, right, vertices[:-1]


def transform(pose, xy):
    x, y, heading = pose
    c, s = math.cos(math.radians(heading)), math.sin(math.radians(heading))
    return np.array([x + c * xy[0] - s * xy[1], y + s * xy[0] + c * xy[1]])


def grade_lap(case, dest):
    run = next(dest.glob("exp*/sim.json")).parent
    sim = json.loads((run / "sim.json").read_text())
    config = json.loads((run / "config.json").read_text())
    flags = config["args"]
    if flags["truth"] or not flags["short_probes"] or not flags["right_probe"]:
        raise ValueError(f"Unexpected formal controller options in {run}")
    events = [json.loads(line) for line in (run / "events.jsonl").read_text().splitlines()]
    truth = np.loadtxt(run / "truth_pose.csv", delimiter=",", skiprows=1, ndmin=2)
    frames = np.unique(np.r_[np.arange(0, len(truth), 25), len(truth) - 1])
    sampled = truth[frames]
    lengths, turns, headings, tangent, right, vertices = geometry(case)
    count = len(lengths)
    matches = []
    for i in range(count):
        delta = sampled[:, 1:3] - vertices[i]
        along, gap = delta @ tangent[i], delta @ right[i]
        matches.append((along >= -25) & (along <= lengths[i] + 25) & (gap >= 205) &
                       (gap <= 385) & (abs(wrap(sampled[:, 3] - headings[i])) <= 15))
    cursor, visits = 0, []
    for i in [*range(count), 0, 1]:
        candidates = np.flatnonzero(matches[i][cursor:])
        if not len(candidates):
            break
        index = cursor + int(candidates[0])
        visits.append(index)
        cursor = index + 1
    ordered = len(visits) == count + 2
    extra = bool(ordered and np.any(matches[2][cursor:]))
    physically_done = False
    if ordered and not extra and matches[1][-1]:
        returned_distance = np.linalg.norm(sampled[-1, 1:3] - sampled[visits[1], 1:3])
        physically_done = bool(returned_distance <= 180)

    corners = [e for e in events if e.get("ev") == "corner"]
    prefix = 0
    for k, entry in enumerate(corners):
        i = (k + 1) % count
        frame = min(len(truth) - 1, np.searchsorted(truth[:, 0], entry["frame"]))
        pose = truth[frame]
        delta = pose[1:3] - vertices[i]
        expected_kind = "concave" if turns[k % count] > 0 else "convex"
        if (entry["kind"] != expected_kind or abs(wrap(pose[3] - headings[i])) > 15
                or not -90 <= delta @ tangent[i] <= lengths[i] + 90
                or not 180 <= delta @ right[i] <= 420):
            break
        prefix += 1
    declared = bool(config.get("closed"))
    correct_stop = declared and physically_done and not sim["error"]
    stops = [e.get("reason") or e["step_ev"] for e in events
             if e.get("step_ev") in ("lap_stop", "no_progress", "low_battery")]
    row = {key: case[key] for key in ("id", "batch", "map", "floor", "fault", "seed", "force_N")}
    row.update(
        walls=count, commits=len(corners), physical_witnesses=min(count, len(visits)), ordered_return=ordered,
        closed=declared, first_return_and_stop=bool(correct_stop), strict=bool(correct_stop and prefix == count + 1 == len(corners)),
        extra_after_return=extra, false_declaration=bool(declared and not correct_stop), topology_correct_prefix=prefix,
        stop=(stops[-1] if stops else sim["error"] or "stopped_during_maneuver"), sim_min=round(sim["sim_seconds"] / 60, 2),
    )
    probes = [e for e in events if e.get("ev") == "probe"]
    physical = [json.loads(line) for line in (dest / "physical_probes.jsonl").read_text().splitlines()]
    aligned = len(probes) == len(physical) and all(
        e["side"] == z["side"] and abs(e["max_mm"] - z["limit"]) <= 0.51 for e, z in zip(probes, physical))
    start_hits = outgoing_hits = 0
    if aligned and len(visits) > count:
        for event, stroke in zip(probes, physical):
            if (not event["contact"] or event["side"] not in ("A", "P", "L", "S")
                    or (event["side"] == "S" and event.get("by") != "reach")):
                continue
            face = stroke.get("actual_wall")
            frame = event["frame_end"]
            previous_face_frame = sampled[visits[count - 1], 0]
            if face == "wall_0" and frame > previous_face_frame:
                if len(visits) <= count + 1 or frame <= sampled[visits[count + 1], 0]:
                    start_hits += 1
            if face == "wall_1" and len(visits) > count + 1 and frame > sampled[visits[count], 0]:
                outgoing_hits += 1
    row.update(physical_start_wall_revisit=len(visits) > count,
               physical_reported_return_start_side_hits=start_hits,
               physical_reported_return_outgoing_side_hits=outgoing_hits,
               both_revisited_face_identities=bool(start_hits and outgoing_hits))
    row["probe_timing_alignment"] = aligned
    strokes = []
    for k, stroke in enumerate(physical):
        event = probes[k] if aligned else {}
        result = grade_stroke(case, k, stroke, event, truth, lengths, tangent, right, vertices)
        if result:
            strokes.append(result)
    association = count_faces(events, physical, row) if aligned else {}
    return row, strokes, association


def grade_stroke(case, index, stroke, event, truth, lengths, tangent, right, vertices):
    side = stroke["side"]
    if side not in ("A", "P", "L", "S"):
        return None
    if side == "S" and not (stroke.get("reported_phase") == "reach" or event.get("by") == "reach" or stroke["limit"] <= 10.01):
        return None
    lateral = stroke.get("reach", event.get("reach")) if side == "S" else stroke["limit"]
    lateral = 0.0 if lateral is None else float(lateral)
    start = stroke["start_pose"]
    shift = {"A": 60, "P": -60, "S": 20, "L": 0}[side]
    origin = transform(start, (shift, stroke["origin"][1]))
    direction = transform(start, (0, 1)) - start[:2]
    nearest = math.inf
    for j, length in enumerate(lengths):
        cosine = direction @ right[j]
        if abs(cosine) < 1e-7:
            continue
        distance = (vertices[j] - origin) @ right[j] / cosine
        along = (origin + direction * distance - vertices[j]) @ tangent[j]
        if 0 <= distance < nearest and 0 <= along <= length:
            nearest = distance
    nominal = 8 <= nearest <= lateral - 8
    wall = stroke["actual_wall"]
    contact = wall is not None
    report = stroke["reported"]
    error = recoil = peak = None
    if contact:
        j = int(wall.split("_")[1])
        displacement = np.array(stroke["end_pose"][:2]) - start[:2]
        recoil = round(float(displacement @ right[j]), 3)
        if event:
            i0 = max(0, np.searchsorted(truth[:, 0], event["frame_start"]) - 1)
            i1 = min(len(truth), np.searchsorted(truth[:, 0], event["frame_end"]) + 1)
            if i1 > i0:
                peak = round(float(np.max((truth[i0:i1, 1:3] - start[:2]) @ right[j])), 3)
        if report:
            measured = transform(stroke["report_pose"], stroke["report_body_target"])
            along = np.clip((measured - vertices[j]) @ tangent[j], 0, lengths[j])
            error = round(float(np.linalg.norm(measured - vertices[j] - along * tangent[j])), 3)
    result = {key: case[key] for key in ("id", "batch", "map", "floor", "fault")}
    result.update(
        stroke=index, side=side, extent="compact" if lateral < 94.5 else "full", limit_mm=round(lateral, 1),
        nominally_reachable=bool(nominal), physical_touch=contact, masked=stroke["masked"],
        proxy_hit=stroke["proxy_would_hit"], reported=report, natural_miss=bool(contact and not report and not stroke["masked"]),
        nominal_miss=bool(nominal and not report and not stroke["masked"]), miss_without_touch=bool(nominal and not contact),
        false_report=bool(report and not contact), observed_point_to_wall_mm=error, end_recoil_mm=recoil, peak_recoil_mm=peak,
    )
    return result


def count_faces(events, physical, lap):
    idx, settled, turning = 0, 0, False
    chain = []
    hits = wrong = triplets = mixed = 0
    for event in events:
        kind = event.get("ev")
        if kind in ("motion_start", "turn_start", "turn_abort", "corner"):
            chain.clear()
        if kind == "corner":
            settled += 1
            turning = False
        elif kind == "turn_start":
            turning = True
        elif kind == "turn_abort":
            turning = False
        if kind != "probe":
            continue
        wall = physical[idx].get("actual_wall")
        idx += 1
        side = event["side"]
        if (not event["contact"] or wall is None or side not in ("A", "P", "L", "S")
                or (side == "S" and event.get("by") != "reach")):
            chain.clear()
            continue
        wall = int(wall.split("_")[1])
        if not turning and settled <= lap["topology_correct_prefix"]:
            hits += 1
            wrong += wall != settled % lap["walls"]
        chain = (chain + [(side, wall)])[-3:]
        if [s for s, _ in chain] in (["A", "P", "L"], ["P", "A", "L"]):
            triplets += 1
            mixed += len({w for _, w in chain}) > 1
    return dict(id=lap["id"], verified_tracking_hits=hits, other_face_tracking_hits=wrong,
                stationary_reported_triplets=triplets, mixed_wall_triplets=mixed)


def write_csv(file, rows):
    if rows:
        with file.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=rows[0])
            writer.writeheader()
            writer.writerows(rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    suite = parser.add_mutually_exclusive_group()
    suite.add_argument("--reserve", dest="suite", action="store_const", const="reserve")
    suite.add_argument("--reserve2", dest="suite", action="store_const", const="reserve2")
    parser.set_defaults(suite="cases")
    args = parser.parse_args()
    cases = json.loads((HERE / f"{args.suite}.json").read_text())
    laps, strokes, faces = [], [], []
    for case in cases:
        dest = args.output / case["id"]
        if not list(dest.glob("exp*/sim.json")):
            continue
        lap, probes, association = grade_lap(case, dest)
        laps.append(lap)
        strokes.extend(probes)
        if association:
            faces.append(association)
    write_csv(args.output / "scores.csv", laps)
    write_csv(args.output / "side_strokes.csv", strokes)
    write_csv(args.output / "association.csv", faces)
    for label, group in ((("reserve" if args.reserve else "primary"), [r for r in laps if r["batch"] != "walk_onset"]),
                         ("delayed-loss", [r for r in laps if r["batch"] == "walk_onset"])):
        print(f"{label}: {sum(r['strict'] for r in group)}/{len(group)} completed with correct topology")
