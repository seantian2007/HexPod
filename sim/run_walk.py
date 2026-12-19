"""Walk the simulated hexapod straight and compare commanded odometry with where it really went.

From the repo root (the folder with constants.py):
    python -m sim.run_walk                     # ripple, 300 mm, no window
    python -m sim.run_walk --view              # same, with the 3D viewer in real time
    python -m sim.run_walk --dist 300 --calls 6    # 6 x walk(50) instead of 1 x walk(300)
    python -m sim.run_walk --gait tripod --friction 0.6 --kp 10

It drives the robot the way utils/robot.py walk() does: stick ly from the remaining odometry
distance, a small rx to hold the heading (here from the true yaw, i.e. a perfect IMU), and waits
until every foot is down. A CSV of every frame goes to sim/logs/.
"""
import argparse
import csv
import math
import os
import time

import numpy as np

from .hexsim import HexSim, DT, LEGS, HERE


def clip(v, lo, hi):
    return max(lo, min(hi, v))


class Runner:
    def __init__(self, sim, viewer=None, rows=None, frames=None):
        self.sim, self.viewer, self.rows, self.frames = sim, viewer, rows, frames

    def frame(self, lx=0.0, ly=0.0, rx=0.0):
        s = self.sim
        t0 = time.time()
        cmd = s.frame(lx, ly, rx)
        if self.rows is not None:
            p = s.true_pose()
            self.rows.append([round(s.t, 3), lx, ly, rx, *np.round(cmd, 3), *np.round(s.odo, 2),
                              *np.round(p, 2), *s.contacts().astype(int)])
        if self.frames is not None:                  # for sim/replay.html: body pose + 18 joint angles
            q = s.data.qpos
            self.frames.append([round(float(v), 5) for v in q[:7]] +
                               [round(float(v), 4) for v in q[7:25]] + [int(c) for c in s.contacts()])
        if self.viewer is not None:
            if not self.viewer.is_running():
                raise SystemExit('viewer closed')
            self.viewer.sync()
            time.sleep(max(0.0, DT - (time.time() - t0)))   # real time

    def walk(self, dist, hold_heading=True):
        """Same logic as Robot.walk() with scale 1: stop when the commanded odometry says dist."""
        s = self.sim
        x0, y0 = s.odo[0], s.odo[1]
        yaw0 = s.true_pose()[2]
        need = abs(dist)
        for _ in range(int((need / s.shaper.v_max * 2 + 10) / DT)):
            done = math.hypot(s.odo[0] - x0, s.odo[1] - y0)
            if done >= need:
                break
            ly = math.copysign(clip((need - done) / 40.0, 0.3, 1.0), dist)
            rx = 0.0
            if hold_heading:
                err = (yaw0 - s.true_pose()[2] + 180) % 360 - 180
                rx = -clip(err / 10.0, -0.3, 0.3)
            self.frame(0.0, ly, rx)
        self.wait_stopped()

    def wait_stopped(self, max_s=10.0):
        for _ in range(int(max_s / DT)):
            if self.sim.stopped:
                break
            self.frame()
        for _ in range(int(0.3 / DT)):              # let the body come to rest
            self.frame()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--gait', default='ripple', choices=['tripod', 'ripple', 'wave'])
    ap.add_argument('--dist', type=float, default=300.0, help='total commanded distance, mm (+ forward)')
    ap.add_argument('--calls', type=int, default=1, help='split dist into this many walk() calls')
    ap.add_argument('--no-hold', action='store_true', help='no heading hold (open loop sticks)')
    ap.add_argument('--friction', type=float, default=None, help='foot/floor sliding friction (model: 0.9)')
    ap.add_argument('--kp', type=float, default=None, help='servo gain N m/rad (model: 20)')
    ap.add_argument('--slope', type=float, default=0.0, help='floor slope, deg, downhill = forward (+) / backward (-)')
    ap.add_argument('--view', action='store_true', help='open the MuJoCo viewer (real time)')
    ap.add_argument('--no-csv', action='store_true')
    ap.add_argument('--export', metavar='JSON', help='save every frame (qpos + contacts) for sim/replay.html')
    args = ap.parse_args()

    sim = HexSim(args.gait, friction=args.friction, kp=args.kp, slope_deg=args.slope)
    rows = None if args.no_csv else []
    frames = [] if args.export else None
    p0 = sim.true_pose()

    def go(viewer=None):
        r = Runner(sim, viewer, rows, frames)
        for _ in range(args.calls):
            r.walk(args.dist / args.calls, hold_heading=not args.no_hold)

    if args.view:
        import mujoco.viewer
        with mujoco.viewer.launch_passive(sim.model, sim.data) as v:
            v.cam.distance, v.cam.elevation, v.cam.azimuth = 1.0, -25, 135
            go(v)
            print('done: close the viewer window to exit')
            while v.is_running():
                v.sync()
                time.sleep(0.05)
    else:
        t0 = time.time()
        go()
        print(f'simulated {sim.t:.1f} s in {time.time() - t0:.1f} s of wall time')

    p1 = sim.true_pose()
    yaw0 = math.radians(p0[2])
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    fwd = dx * math.cos(yaw0) + dy * math.sin(yaw0)       # along the starting heading
    left = -dx * math.sin(yaw0) + dy * math.cos(yaw0)     # + = drifted left
    odo = math.hypot(sim.odo[0], sim.odo[1])
    print(f'gait {args.gait}, {args.calls} x walk({args.dist / args.calls:.0f} mm)')
    print(f'  commanded odometry : {odo:7.1f} mm')
    print(f'  real forward       : {fwd:7.1f} mm   -> s = real / odo = {fwd / odo if odo else float("nan"):.3f}')
    print(f'  real sideways      : {left:+7.1f} mm  (+ = left)')
    print(f'  yaw change         : {p1[2] - p0[2]:+7.2f} deg')
    print(f'  IK failures {sim.ik_fail}, speed clamps {sim.clamps}')

    if frames is not None:
        import json
        meta = {'gait': args.gait, 'calls': args.calls, 'dist': args.dist, 'dt': DT,
                'odo_mm': round(odo, 1), 'fwd_mm': round(fwd, 1), 'left_mm': round(left, 1),
                'dyaw_deg': round(p1[2] - p0[2], 2),
                'columns': 'qpos[0:7] (x y z m, quat w x y z), 18 joint angles rad (R1..L3 coxa femur tibia), 6 contacts'}
        with open(args.export, 'w') as f:
            json.dump({'meta': meta, 'frames': frames}, f, separators=(',', ':'))
        print(f'  replay data: {args.export}')

    if rows is not None:
        os.makedirs(os.path.join(HERE, 'logs'), exist_ok=True)
        path = os.path.join(HERE, 'logs', time.strftime('walk_%Y%m%d_%H%M%S.csv'))
        with open(path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'lx', 'ly', 'rx', 'cmd_vx', 'cmd_vy', 'cmd_w', 'odo_x', 'odo_y', 'odo_yaw',
                        'true_x', 'true_y', 'true_yaw'] + [f'contact_{n}' for n in LEGS])
            w.writerows(rows)
        print(f'  log: {path}')


if __name__ == '__main__':
    main()
