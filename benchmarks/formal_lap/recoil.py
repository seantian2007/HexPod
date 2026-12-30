"""Measure the incremental body recoil from a wall using a matched robot in free air."""
import argparse
import csv
import itertools
import json
import os
from pathlib import Path
import sys


def trial(make_sim, motion_type, raw_motion, params, mu, gap, side, threshold):
    plant = dict(params, mu_x=mu, mu_y=mu)
    wall_y = 260.38 + gap
    wall = make_sim("ripple", plant, walls=[((-1500, wall_y), (1500, wall_y))], place_tripod=False)
    air = make_sim("ripple", plant, walls=[], place_tripod=False)
    for robot in (wall, air):
        for _ in range(50):
            robot.frame(0, 0, 0)
    offset = wall.true_pose()[1] - air.true_pose()[1]
    motion = motion_type(side, 95 if side == "L" else 10, 50, 20, 0, 70, threshold)
    peak_force = peak_displacement = 0.0
    while True:
        if motion.phase in ("out", "reach"):
            peak_force = max(peak_force, raw_motion._wall_force(motion, wall))
        target = motion.next(wall)
        if target is None:
            break
        for robot in (wall, air):
            robot.frame(0, 0, 0, override=(motion.leg, target))
        peak_displacement = max(peak_displacement, offset - (wall.true_pose()[1] - air.true_pose()[1]))
    for robot in (wall, air):
        for _ in range(25):
            robot.frame(0, 0, 0)
    residual = offset - (wall.true_pose()[1] - air.true_pose()[1])
    return dict(mu=mu, gap_mm=gap, probe=side, force_proxy_N=threshold, physically_touched=peak_force > 1e-6,
                reported=motion.contact, peak_contact_N=round(peak_force, 3),
                air_corrected_peak_outward_mm=round(peak_displacement, 3), air_corrected_residual_mm=round(residual, 3))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("repo", type=Path)
    parser.add_argument("output_csv", type=Path)
    args = parser.parse_args()
    repo, output = args.repo.resolve(), args.output_csv.resolve()
    os.chdir(repo)
    sys.path.insert(0, str(repo))
    os.environ.update(SIM_PHYS_PROBE="1", SIM_FORCE_READOUT="1", SIM_LINK_WALLS="1")
    from sim.fit_bias import make_sim
    from sim.mj_link import ProbeMotion
    from stroke_protocol import install
    firmware_path = install()
    params = json.loads((repo / "sim/data/fit_cma_run2_final.json").read_text())["params"]
    settings = itertools.product((0.16, 0.48, 0.91), (30.0, 62.0, 84.0), ("L", "S"), (1.5, 2.0, 3.0))
    with output.open("w", newline="") as stream:
        writer = None
        for setting in settings:
            row = trial(make_sim, firmware_path, ProbeMotion, params, *setting)
            if writer is None:
                writer = csv.DictWriter(stream, fieldnames=row)
                writer.writeheader()
            writer.writerow(row)
