"""Per-move odometry error of a simulated lap, from its frame log and truth_pose.csv.

Every stretch of frames with a non-zero command is one move. For each move:
  commanded = the firmware odometry's change, written in the body frame at the move's start
  true      = the MuJoCo body pose's change, in the same frame
  error     = true - commanded: (along mm, left mm, yaw deg)
Moves are grouped by type (walk +/-, strafe +/-, turn +/-) and the mean / sd / covariance of the
error is printed: the motion model this lap would give the EKF.

    python -m sim.lap_truth logs/exp4_formal_<date>_<time> [more folders]
"""
import csv
import glob
import json
import math
import os
import sys

import numpy as np


def load(folder):
    fr = [f for f in glob.glob(os.path.join(folder, '2*.csv'))]
    rows = list(csv.DictReader(open(fr[0])))
    tru = {int(r['frame']): r for r in csv.DictReader(open(os.path.join(folder, 'truth_pose.csv')))}
    return rows, tru


def moves(rows, tru):
    out, cur = [], None
    for r in rows:
        k = int(float(r['frame']))
        if k not in tru:
            continue
        vx, vy, w = float(r['vx']), float(r['vy']), float(r['w'])
        on = abs(vx) + abs(vy) + abs(w) > 1e-6
        t = tru[k]
        rec = (float(r['odo_x']), float(r['odo_y']), float(r['odo_yaw']),
               float(t['X']), float(t['Y']), float(t['yaw']), vx, vy, w)
        if on and cur is None:
            cur = dict(start=rec, cmd=[0.0, 0.0, 0.0], n=0)
        if cur is not None:
            cur['end'] = rec
            if on:
                cur['cmd'][0] += abs(vx); cur['cmd'][1] += abs(vy); cur['cmd'][2] += abs(w)
                cur['n'] += 1
                cur['quiet'] = 0
            else:
                cur['quiet'] = cur.get('quiet', 0) + 1
                if cur['quiet'] > 25:                     # 0.5 s still = the move is over
                    out.append(cur)
                    cur = None
    return out


def classify(m):
    s, e = m['start'], m['end']
    a = math.radians(s[2])
    dx, dy = e[0] - s[0], e[1] - s[1]
    c_al, c_le = math.cos(a) * dx + math.sin(a) * dy, -math.sin(a) * dx + math.cos(a) * dy
    c_yaw = e[2] - s[2]
    b = math.radians(s[5])
    tx, ty = e[3] - s[3], e[4] - s[4]
    t_al, t_le = math.cos(b) * tx + math.sin(b) * ty, -math.sin(b) * tx + math.cos(b) * ty
    t_yaw = (e[5] - s[5] + 180) % 360 - 180
    kind = max(range(3), key=lambda i: m['cmd'][i] * (1 if i < 2 else 3))   # deg/s weighted vs mm/s
    name = ['walk', 'strafe', 'turn'][kind]
    amt = [c_al, c_le, c_yaw][kind]
    name += ' +' if amt >= 0 else ' -'
    return name, [c_al, c_le, c_yaw], [t_al - c_al, t_le - c_le, t_yaw - c_yaw]


def main(folders):
    groups = {}
    for f in folders:
        rows, tru = load(f)
        for m in moves(rows, tru):
            name, cmd, err = classify(m)
            if name.startswith('turn') and abs(cmd[2]) < 2 or not name.startswith('turn') and abs(cmd[0]) + abs(cmd[1]) < 3:
                name = 'tiny ' + name.split()[0]
            groups.setdefault(name, []).append((cmd, err))
    print('error = true - commanded, body frame at the move start: along mm, left mm, yaw deg')
    print(f'{"move":10s} {"n":>4s}  {"mean cmd":>18s}   {"mean err":>22s}   {"sd err":>20s}   err per 100 mm or 90 deg')
    res = {}
    for name in sorted(groups):
        c = np.array([g[0] for g in groups[name]]); e = np.array([g[1] for g in groups[name]])
        mc, me = c.mean(0), e.mean(0)
        sd = e.std(0, ddof=1) if len(e) > 1 else np.full(3, np.nan)
        size = abs(mc[2]) / 90 if name.split()[-2:][0].startswith('turn') else (abs(mc[0]) + abs(mc[1])) / 100
        per = me / size if size > 0 else me
        print(f'{name:10s} {len(e):4d}  ({mc[0]:6.1f},{mc[1]:6.1f},{mc[2]:6.1f})   ({me[0]:+6.1f},{me[1]:+6.1f},{me[2]:+6.2f})   '
              f'({sd[0]:5.1f},{sd[1]:5.1f},{sd[2]:5.2f})   ({per[0]:+5.1f},{per[1]:+5.1f},{per[2]:+5.2f})')
        res[name] = dict(n=len(e), mean_cmd=mc.tolist(), mean_err=me.tolist(), sd_err=sd.tolist(),
                         cov=np.cov(e.T).tolist() if len(e) > 2 else None)
    return res


if __name__ == '__main__':
    r = main(sys.argv[1:])
    if len(sys.argv) == 2:
        json.dump(r, open(os.path.join(sys.argv[1], 'lap_truth.json'), 'w'), indent=1)
