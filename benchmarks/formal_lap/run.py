"""Replay a frozen set of polygon courses using the target checkout's formal Ripple entry point."""
import argparse
import hashlib
import importlib.metadata
import json
import math
import os
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent


def file_hash(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def source_identity(repo, manifest):
    def git(*args):
        return subprocess.check_output(["git", "-C", str(repo), *args], text=True).strip()

    packages = {name: importlib.metadata.version(name) for name in ("mujoco", "numpy", "matplotlib", "pyserial")}
    return {
        "commit": git("rev-parse", "HEAD"),
        "tracked_source_diff": hashlib.sha256(git("diff", "HEAD", "--").encode()).hexdigest(),
        "cases_sha256": file_hash(manifest),
        "runner_sha256": file_hash(Path(__file__)),
        "stroke_protocol_sha256": file_hash(HERE / "stroke_protocol.py"),
        "python": sys.version.split()[0],
        "packages": packages,
    }


def run_child(repo, output, case, suite):
    target = output / case["id"]
    target.mkdir(parents=True, exist_ok=True)
    finished = list(target.glob("exp*/sim.json"))
    if len(finished) == 1:
        return
    if list(target.glob("exp*")):
        raise RuntimeError(f"Ambiguous or incomplete measurement in {target}. Use a fresh output directory.")
    env = dict(os.environ)
    env.update(
        SIM_PHYS_PROBE="1", SIM_FORCE_READOUT="1", SIM_PROBE_FN=str(case["force_N"]),
        SIM_LINK_WALLS="1", SIM_ACTIVE_GYRO="1", SIM_FLOOR_STRIPES=str(int(case["floor"] == "stripes")),
        OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1", VECLIB_MAXIMUM_THREADS="1",
        PYTHONDONTWRITEBYTECODE="1", PYTHONUNBUFFERED="1",
    )
    command = [sys.executable, str(Path(__file__).resolve()), str(repo), str(output), "--case", case["id"]]
    if suite != "cases":
        command.append(f"--{suite}")
    print("Starting", case["id"], flush=True)
    with (target / "stdout").open("w", encoding="utf-8") as log:
        result = subprocess.run(command, cwd=repo, env=env, stdout=log, stderr=subprocess.STDOUT)
    if len(list(target.glob("exp*/sim.json"))) != 1:
        raise RuntimeError(f"Trial {case['id']} produced no final simulator record. See {target / 'stdout'}.")
    print("Finished", case["id"], "process", result.returncode, flush=True)


def install_audit(case, observations):
    import mujoco
    import numpy as np
    from stroke_protocol import install
    from utils.runlog import RunLog

    stroke_type = install()
    original_sense = stroke_type.sense
    original_next = stroke_type.next
    original_event = RunLog.ev
    eligible = {"compact": 0, "full": 0}
    walks = 0
    control_pass = 0

    def log_event(logger, event_kind, /, **fields):
        nonlocal walks, control_pass
        if event_kind == 'step':
            control_pass = fields.get('k', control_pass)
        if event_kind == "motion_end" and fields.get("action") == "walk" and abs(fields.get("amount") or 0) > 1:
            walks += 1
        return original_event(logger, event_kind, **fields)

    def wall_contact(stroke, sim):
        if not hasattr(sim, "_audit_walls"):
            sim._audit_walls = {i for i in range(sim.model.ngeom) if sim.model.geom(i).name.startswith("wall_")}
        toe = sim.foot_geoms[stroke.leg]
        peak, wall = 0.0, None
        for i, contact in enumerate(sim.data.contact[:sim.data.ncon]):
            if toe not in (contact.geom1, contact.geom2):
                continue
            other = contact.geom2 if contact.geom1 == toe else contact.geom1
            if other not in sim._audit_walls:
                continue
            force = np.zeros(6)
            mujoco.mj_contactForce(sim.model, sim.data, i, force)
            if force[0] > peak:
                peak, wall = float(force[0]), sim.model.geom(other).name
        return peak, wall

    def sense(stroke, sim):
        peak, wall = wall_contact(stroke, sim)
        rec = stroke.rec
        if peak > 1e-6 and rec["actual_wall"] is None:
            rec.update(actual_wall=wall, actual_touch_ext=round(stroke.ext, 2), first_touch_pose=sim.true_pose())
        rec["peak_wall_N"] = max(rec["peak_wall_N"], peak)
        if rec["masked"] or not original_sense(stroke, sim):
            return False
        rec["proxy_would_hit"] = True
        side_stroke = stroke.side in ("A", "P", "L") or (stroke.side == "S" and stroke.phase == "reach")
        inject = case["fault"] == "compact_and_full" or (case["fault"] == "loss_after_walk8" and walks >= 8)
        rare = case["fault"] == "intermittent7" and walks >= 5
        mask = case["fault"] == "startup_middle" and stroke.side == "L" and control_pass <= 1
        if (rare or inject) and side_stroke:
            extent = "compact" if (stroke.reach if stroke.side == "S" else stroke.limit) < 94.5 else "full"
            index = eligible[extent]
            eligible[extent] += 1
            mask = (index + case["phase"]) % 7 == 0 if rare else (index + case["phase"]) % 5 in (0, 1)

        if mask:
            rec["masked"] = True
            stroke.contact = False
            stroke.first_hit = None
            stroke.reason = "max_reach"
            stroke.hit_xyz = [math.nan] * 3
            stroke.hit_ext = 0.0
            return False
        rec.update(report_pose=sim.true_pose(), reported_phase=stroke.phase)
        return True

    def advance(stroke, sim):
        if not hasattr(stroke, "rec"):
            stroke.rec = dict(
                side=stroke.side, limit=float(stroke.limit), reach=float(stroke.reach), leg=stroke.leg,
                origin=stroke.origin.tolist(), start_pose=sim.true_pose(), actual_wall=None,
                peak_wall_N=0.0, proxy_would_hit=False, masked=False,
            )
        target = original_next(stroke, sim)
        if target is None and "reported" not in stroke.rec:
            stroke.rec.update(
                reported=bool(stroke.contact), end_pose=sim.true_pose(),
                report_body_target=[float(x) for x in stroke.hit_xyz] if stroke.contact else None,
            )
            observations.write(json.dumps(stroke.rec, default=lambda value: value.tolist(), allow_nan=False) + "\n")
        return target

    RunLog.ev = log_event
    stroke_type.sense = sense
    stroke_type.next = advance


def simulate(repo, output, case):
    sys.path.insert(0, str(repo))
    from sim import run_lap

    dest = output / case["id"]
    course = dest / "course.json"
    course.write_text(json.dumps(case["course"]), encoding="utf-8")
    bias = json.loads((repo / "sim/data/fit_cma_run2_final.json").read_text())
    if case["floor"] != "stripes":
        bias["params"].update(mu_x=case["mu_x"], mu_y=case["mu_y"])
    physics = dest / "physics.json"
    physics.write_text(json.dumps(bias), encoding="utf-8")
    sys.argv = [
        run_lap.__file__, "--course", str(course), "--seed", str(case["seed"]), "--bias", str(physics),
        "--rot", str(case["rotation_deg"]), "--right-probe", "--short-probes", "--max-steps", str(case.get("max_steps", 240)),
        "--speed", "55", "--output", str(dest),
    ]
    with (dest / "physical_probes.jsonl").open("w", buffering=1, encoding="utf-8") as audit:
        install_audit(case, audit)
        run_lap.main()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("repo", type=Path, help="Target code checkout")
    parser.add_argument("output", type=Path, help="Separate output folder for this source version")
    suite = parser.add_mutually_exclusive_group()
    suite.add_argument("--reserve", dest="suite", action="store_const", const="reserve")
    suite.add_argument("--reserve2", dest="suite", action="store_const", const="reserve2")
    parser.set_defaults(suite="cases")
    parser.add_argument("--ids", nargs="+", help="Restrict to named cases")
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--case", help=argparse.SUPPRESS)
    args = parser.parse_args()
    repo, output = args.repo.resolve(), args.output.resolve()
    manifest = HERE / f"{args.suite}.json"
    cases = json.loads(manifest.read_text())
    if args.case:
        simulate(repo, output, next(c for c in cases if c["id"] == args.case))
    else:
        output.mkdir(exist_ok=True, parents=True)
        identity = source_identity(repo, manifest)
        stamp = output / "source.json"
        if stamp.exists() and json.loads(stamp.read_text()) != identity:
            parser.error("The existing output is associated with different source, input or runtime versions.")
        stamp.write_text(json.dumps(identity, indent=2) + "\n", encoding="utf-8")
        if args.ids:
            unknown = set(args.ids) - {c["id"] for c in cases}
            if unknown:
                parser.error(f"Unknown case identifiers {sorted(unknown)}")
            cases = [c for c in cases if c["id"] in args.ids]
        with ThreadPoolExecutor(max_workers=args.workers) as pool:
            list(pool.map(lambda case: run_child(repo, output, case, args.suite), cases))
