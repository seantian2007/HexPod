"""How each gait really moves, as a distribution: walk / strafe / turn with utils.robot.Robot on the
simulated robot, many randomized robots per gait (friction, servo gain, zero errors, deadband,
gyro drift drawn from hexsim.RANDOM_RANGES).

For every move the error e = true motion - commanded motion is written in the body frame at the
start of the move:  e_along (mm), e_cross (mm, + = left), e_yaw (deg). Its mean is the systematic
part of the odometry drift, its covariance the random part: together the motion model the EKF's
prediction step needs (instead of one scale s).

    python -m sim.gait_stats                      # 3 gaits x 8 robots, ~2 min
    python -m sim.gait_stats --gaits ripple --n 20 --out sim/logs/ripple_stats.json
"""
import argparse
import json
import math
import os
import sys

import numpy as np

import utils.robot as ur                                        # noqa: E402
from utils.robot import Robot                                   # noqa: E402

ur.get_ready = lambda link, gait: None                          # the sim starts in RUN, in its gait
from .harness import make_link                                  # noqa: E402

MOVES = [('walk', 300.0), ('walk', 50.0), ('strafe', 150.0), ('strafe', -150.0), ('turn', 90.0), ('turn', -90.0)]


def body_err(p0, p1, kind, amount):
    """true minus commanded, in the start pose's body frame: (along mm, cross mm, yaw deg)."""
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    c, s = math.cos(math.radians(p0[2])), math.sin(math.radians(p0[2]))
    fwd, left = c * dx + s * dy, -s * dx + c * dy
    dyaw = (p1[2] - p0[2] + 180) % 360 - 180
    cmd = {'walk': (amount, 0, 0), 'strafe': (0, amount, 0), 'turn': (0, 0, amount)}[kind]
    return [fwd - cmd[0], left - cmd[1], dyaw - cmd[2]]


def run_robot(gait, seed, kind='mj', reps=2, speed=40.0):
    link, clock = make_link(kind, walls=None, seed=seed, gait=gait, max_speed=speed)
    bot = Robot(link, record=False, gait=gait)
    clock.sleep(1.0)
    out = []
    for _ in range(reps):
        for mv, amt in MOVES:
            p0 = (link.X, link.Y, link.yaw)
            o0 = (link.ox, link.oy, link.oyaw)
            if mv == 'walk':
                bot.walk(amt)
            elif mv == 'strafe':
                bot.strafe(amt)
            else:
                bot.turn(amt, comp=False)
            clock.sleep(0.5)
            p1 = (link.X, link.Y, link.yaw)
            o1 = (link.ox, link.oy, link.oyaw)
            odo = math.hypot(o1[0] - o0[0], o1[1] - o0[1])
            out.append(dict(move=mv, cmd=amt, err=body_err(p0, p1, mv, amt), odo=odo, t=clock.t))
    bot.close() if hasattr(bot, 'close') else None
    link._stop.set()
    params = getattr(getattr(link, 'sim', None), 'params', {})
    return out, {k: (v.tolist() if hasattr(v, 'tolist') else v) for k, v in params.items()}


def summarize(rows):
    res = {}
    for mv, amt in MOVES:
        e = np.array([r['err'] for r in rows if r['move'] == mv and r['cmd'] == amt])
        if len(e) == 0:
            continue
        res[f'{mv} {amt:+.0f}'] = dict(n=len(e), mean=e.mean(0).round(2).tolist(),
                                       sd=e.std(0, ddof=1).round(2).tolist() if len(e) > 1 else None,
                                       cov=np.cov(e.T).round(2).tolist() if len(e) > 2 else None)
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--gaits', default='tripod,ripple,wave')
    ap.add_argument('--n', type=int, default=8, help='randomized robots per gait')
    ap.add_argument('--reps', type=int, default=2, help='times each robot does the move list')
    ap.add_argument('--kind', default='mj', choices=['mj', 'kin'])
    ap.add_argument('--out', default=None)
    a = ap.parse_args()
    allres = {}
    for gait in a.gaits.split(','):
        rows, params = [], []
        for seed in range(a.n):
            r, p = run_robot(gait, seed + 1, a.kind, a.reps)
            rows += [dict(x, seed=seed + 1) for x in r]
            print(f'  {gait} robot {seed + 1}/{a.n} done', flush=True)
            params.append(p)
        allres[gait] = dict(summary=summarize(rows), rows=rows, params=params)
        print(f'\n== {gait} ({a.n} robots x {a.reps}); error = true - commanded, body frame: along mm, left mm, yaw deg')
        for k, v in allres[gait]['summary'].items():
            sd = v['sd'] or [float('nan')] * 3
            print(f'  {k:12s} mean ({v["mean"][0]:+6.1f}, {v["mean"][1]:+6.1f}, {v["mean"][2]:+5.2f})'
                  f'   sd ({sd[0]:5.1f}, {sd[1]:5.1f}, {sd[2]:4.2f})', flush=True)
    if a.out:
        os.makedirs(os.path.dirname(a.out) or '.', exist_ok=True)
        json.dump(allres, open(a.out, 'w'), indent=1)
        print('saved', a.out)


if __name__ == '__main__':
    main()
