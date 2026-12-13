"""Back end over ONE lap that was run in two parts (Dec 13): run 1 started on the start wall and stopped
somewhere, run 2 was started again by hand on the wall where run 1 stopped and went on round to the start
wall. Both runs are solved together in one factor graph:

  * each run keeps its own poses, odometry, gyro, slope / calibration factors (utils.backend.build);
  * the wall where run 2 started (run 1's last wall) and the start wall (run 2's last wall) are the SAME
    line variables in both runs: their side contacts tie run 2's frame (heading and offset) to run 1's;
  * the restart: run 2's first pose = run 1's last pose, with --restart-sigma mm (the robot was put back
    by hand near where it stopped). This is the only thing that fixes run 2 ALONG those two walls when
    they are parallel (Dec 12: H and A both run east-west), so the split of length between them depends
    on it; every other wall does not;
  * the lap is then closed: walls start .. last of run 1, then run 2's walls after its first, and the
    start wall again.

Dec 13 additions (the second formal lap):
  * --cut1 T drops the end of run 1 (e.g. a stuck probe loop) from T seconds after run 1's start.
    --cut1-mode drop (default): everything after T goes and run 1 ends at its pose at T; --restart-sigma then
    says how far the robot really moved between T and the restart (tight if the loop did not move it).
    keep-motion: only contacts / calibrations / corners after T go and the odometry stays. Do NOT use it for a
    stuck loop: lap 1's stuck rear-cal loop booked ~1.3 m of backward walking that never happened (H +243%).
  * --join W: the lap wall (name or index) run 2 starts on (default: run 1's last wall). Run-2 wall k is lap wall
    (W + k) mod N. Every run-2 wall that run 1 also walked shares its line, so when run 2 goes on past the start
    and turns onto B, the A->B corner is seen by both runs and the lap is closed along every wall: no wall then
    depends on the restart alone.
  * When the robot was not touched between the runs, use a tight --restart-sigma (e.g. 10-20 mm).

    python3 -m utils.stitch logs/exp4_formal_<run1>/ logs/exp4_formal_<run2>/ [--restart-sigma 150]
    python3 -m utils.stitch run1/ run2/ --cut1 2710 --restart-sigma 15
"""
import argparse
import json
import math
import os

import numpy as np

import x9_close
from utils import backend as B


def _remap(G2, off, wall_map):
    """Factors of run 2 with its variable indices moved by off, and wall line variables replaced."""
    out = []
    for idx, fn, sig, kind in G2.factors:
        new = np.array([wall_map.get(int(i), int(i) + off) for i in idx])
        out.append((new, fn, sig, kind))
    return out


DROP_AFTER_CUT = ('probe', 'cal_stop', 'cal_result', 'corner', 'turn_start', 'loop_closed', 'cal_oblique')


def cut_run(evs, F, cut_s, mode='drop'):
    """Run 1 without its end from cut_s seconds after run_start. Returns (evs, F, info)."""
    t0 = next((e['t'] for e in evs if e.get('ev') == 'run_start'), evs[0]['t'])
    tc = t0 + cut_s
    before = [e for e in evs if e.get('t', 0) <= tc]
    fcut = max((e['frame'] for e in before if e.get('frame') is not None), default=None)
    gone = [e for e in evs if e.get('t', 0) > tc and e.get('ev') in DROP_AFTER_CUT]
    info = dict(cut_s=cut_s, cut_frame=fcut, mode=mode, dropped=len(gone))
    if mode == 'drop':
        keep = before
        sel = F['frame'] <= fcut
        F = {k: v[sel] for k, v in F.items()}
    else:
        keep = [e for e in evs if not (e.get('t', 0) > tc and e.get('ev') in DROP_AFTER_CUT)]
    return keep, F, info


def stitch(f1, f2, truth, restart_sigma=150.0, restart_yaw_sigma=None, abl=None, verbose=False,
           cut1=None, cut1_mode='drop', join=None):
    abl = abl or B.ABLATIONS['full']
    abl = dict(abl, closure=False)
    c1, e1, F1, m1 = B.load_run(f1)
    c2, e2, F2, m2 = B.load_run(f2)
    cut_info = None
    if cut1 is not None:
        e1, F1, cut_info = cut_run(e1, F1, cut1, cut1_mode)
    G1, x01, V1, i1 = B.build(c1, e1, F1, m1, abl, end_stop=True)
    G2, x02, V2, i2 = B.build(c2, e2, F2, m2, abl)
    last1 = max(V1['walls'])
    last2 = max(V2['walls'])
    N = len(truth['walls']) if truth else None
    j0 = last1 if join is None else join        # lap wall that run 2 starts on
    if N is None:
        N = max(last1 + 1, j0 + last2)          # no truth: assume run 2 ends on the start wall
    lap_of2 = {w: (j0 + w) % N for w in V2['WL']}
    shared = {w: lap_of2[w] for w in V2['WL'] if lap_of2[w] in V1['WL']}   # run-2 wall -> run-1 wall
    if not shared:
        raise SystemExit('the two runs share no wall: check --join / --cut1')
    # ---- initial run-2 frame: heading from the first shared wall, position from the restart
    w2s = min(shared)
    a1 = x01[V1['WL'][shared[w2s]][0]]
    a2 = x02[V2['WL'][w2s][0]]
    dpsi = B.wrap(a1 - a2)
    R = B.rot(dpsi)
    t = x01[V1['P'][-1][0:2]] - R @ x02[V2['P'][0][0:2]]   # run 2's first pose on run 1's last
    x02t = x02.copy()
    for P in V2['P']:
        p = R @ x02[P[0:2]] + t
        x02t[P[0]], x02t[P[1]] = p
        x02t[P[2]] = x02[P[2]] + dpsi
    for w, (ia, idd) in V2['WL'].items():
        al = x02[ia] + dpsi
        n = np.array([math.cos(al), math.sin(al)])
        x02t[ia], x02t[idd] = al, x02[idd] + n @ t
    # ---- combined graph
    G = B.Graph()
    G.n = G1.n
    G.eps = list(G1.eps)
    off = G1.n
    wall_map = {}
    for w2, w1 in shared.items():
        for k in range(2):
            wall_map[V2['WL'][w2][k]] = V1['WL'][w1][k]
    keep2 = [i for i in range(G2.n) if i not in wall_map]
    # compact run-2 indices: every run-2 variable that is not a shared wall gets a new slot
    newidx = {}
    for i in keep2:
        newidx[i] = G.n
        G.n += 1
        G.eps.append(G2.eps[i])
    full_map = dict(wall_map)
    full_map.update(newidx)
    G.factors = list(G1.factors)
    for idx, fn, sig, kind in G2.factors:
        if kind == 'anchor':                    # run 2 has no anchor of its own: the shared walls + restart
            continue
        G.factors.append((np.array([full_map[int(i)] for i in idx]), fn, sig, kind))
    x0 = np.zeros(G.n)
    x0[:G1.n] = x01
    for i, j in newidx.items():
        x0[j] = x02t[i]
    P1end = V1['P'][-1]
    P2first = [full_map[i] for i in V2['P'][0]]
    sg_yaw = math.radians(restart_yaw_sigma) if restart_yaw_sigma else 10.0  # yaw: from the walls
    G.add(P1end + P2first,
          lambda v: np.array([v[3] - v[0], v[4] - v[1], B.wrap(v[5] - v[2])]),
          [restart_sigma, restart_sigma, sg_yaw], 'restart')
    x, cost = G.solve(x0, verbose=verbose)
    # ---- the lap, wall by wall: run 1's line where run 1 walked it, else run 2's
    WL2 = {w: [full_map[i] for i in V2['WL'][w]] for w in V2['WL']}
    of_lap2 = {}
    for w, k in lap_of2.items():
        of_lap2.setdefault(k, w)
    seq = []
    for k in range(N):
        if k in V1['WL']:
            seq.append(('1', k))
        elif k in of_lap2:
            seq.append(('2', of_lap2[k]))
        else:
            raise SystemExit(f'lap wall {k} was walked by neither run')
    def line(xv, tag, w):
        ia, idd = (V1['WL'][w] if tag == '1' else WL2[w])
        return (math.degrees(xv[ia]) - 90.0, xv[idd])
    def polygon(xv):
        L_ = [line(xv, *s) for s in seq]
        cs = [x9_close.intersect(L_[k], L_[(k + 1) % len(L_)]) for k in range(len(L_))]
        if any(c is None for c in cs):
            return None
        # wall k runs from corner k-1 (with wall k-1) to corner k (with wall k+1)
        lens = [math.dist(cs[k - 1], cs[k]) for k in range(len(L_))]
        turns = [x9_close.wrap(L_[(k + 1) % len(L_)][0] - L_[k][0]) for k in range(len(L_))]
        return lens, turns
    # a lap wall is seen at both ends (corner before and after) by the same run, or tied across runs:
    # with no wall walked by both runs past a corner, the join walls are only set by the restart
    overlap = sorted(lap_of2[w] for w in shared)
    # a corner seen by both runs (two consecutive lap walls both shared) closes the lap along the walls;
    # without one, the two join walls are only set by the restart
    closed_along = any((k + 1) % N in overlap for k in overlap)
    res = dict(cost=round(cost, 1), n_vars=G.n, n_factors=len(G.factors), restart_sigma=restart_sigma,
               walls_run1=last1 + 1, walls_run2=last2 + 1, join=j0, shared_lap_walls=overlap,
               closed_along=bool(closed_along), cut1=cut_info)
    pg = polygon(x)
    if pg is None:
        res['error'] = 'two consecutive walls almost parallel'
        return res
    L, a = pg
    res['L'] = [round(v, 1) for v in L]
    res['turns'] = [round(v, 2) for v in a]
    G.H = getattr(G, 'H', None)
    try:
        C = G.covariance()
        idxs = sorted({i for s in seq for i in (V1['WL'][s[1]] if s[0] == '1' else WL2[s[1]])})
        grad = np.zeros((len(L), G.n))
        for j in idxs:
            xp = x.copy()
            xp[j] += G.eps[j]
            p2 = polygon(xp)
            if p2:
                grad[:, j] = (np.array(p2[0]) - np.array(L)) / G.eps[j]
        res['L_sigma'] = [round(math.sqrt(max(0.0, g @ C @ g)), 1) for g in grad]
    except Exception as e:
        res['L_sigma_error'] = str(e)
    if truth:
        tL = [10.0 * v for v in truth['walls']]
        ta = [-v for v in truth['turns']]
        names = truth.get('names')
        n = min(len(L), len(tL))
        c = x9_close.compare(L[:n], a[:n], tL[:n], ta[:n])
        res.update(names=names[:n], len_err_pct=[round(v, 1) for v in c['len_err_pct']],
                   len_rms_pct=round(c['len_rms_pct'], 2), turn_rms=round(c['turn_rms'], 2))
        if res.get('L_sigma'):
            z = [(L[i] - tL[i]) / max(res['L_sigma'][i], 1e-6) for i in range(n)]
            res['nees'] = round(sum(v * v for v in z) / n, 2)
        joinw = set() if closed_along else {overlap[0], overlap[-1]}
        inner = [i for i in range(n) if i not in joinw]              # not the walls set only by the restart
        if inner:
            res['len_rms_pct_inner'] = round(math.sqrt(sum(c['len_err_pct'][i] ** 2 for i in inner) / len(inner)), 2)
    return res


def main():
    ap = argparse.ArgumentParser(description='one lap from two runs (run 2 restarted where run 1 stopped)')
    ap.add_argument('run1')
    ap.add_argument('run2')
    ap.add_argument('--truth', default='dec12_course.json')
    ap.add_argument('--restart-sigma', type=float, default=150.0,
                    help='mm: how well run 2 was put back where run 1 stopped (sets the join walls only)')
    ap.add_argument('--ablation', default='full', choices=list(B.ABLATIONS))
    ap.add_argument('--cut1', type=float, help='s after run 1 started: drop run 1 from here (a stuck loop)')
    ap.add_argument('--cut1-mode', default='drop', choices=['drop', 'keep-motion'],
                    help='keep-motion: drop only contacts/cal/corners after the cut (robot ends where it stopped); '
                         'drop: drop everything, run 1 ends at the cut')
    ap.add_argument('--join', help='lap wall (name or index) run 2 starts on; default run 1\'s last wall')
    a = ap.parse_args()
    tr = json.load(open(a.truth)) if a.truth and os.path.exists(a.truth) else None
    join = None
    if a.join is not None:
        names = (tr or {}).get('names') or []
        join = names.index(a.join) if a.join in names else int(a.join)
    r = stitch(a.run1.rstrip('/'), a.run2.rstrip('/'), tr, a.restart_sigma, abl=B.ABLATIONS[a.ablation],
               cut1=a.cut1, cut1_mode=a.cut1_mode, join=join)
    print(json.dumps(r))
    if r.get('L'):
        print('\nstitched lap, wall lengths (cm) +- 1 sigma' + (', tape, error' if tr else '') + ':')
        for i, L in enumerate(r['L']):
            nm = r['names'][i] if r.get('names') else str(i)
            sg = r.get('L_sigma', [None] * len(r['L']))[i]
            line = f'  {nm:>3}: {L / 10:6.1f}' + (f' +- {sg / 10:4.1f}' if sg else '')
            if tr:
                line += f'   tape {tr["walls"][i]:5.1f}   {r["len_err_pct"][i]:+5.1f} %'
            print(line)
        if tr:
            print(f"  shared lap walls {r['shared_lap_walls']}, closed along every wall: {r['closed_along']}")
            print(f"  rms {r['len_rms_pct']} % (without walls set only by the restart {r.get('len_rms_pct_inner')} %), "
                  f"turn rms {r['turn_rms']} deg, NEES {r.get('nees')}")
    with open(os.path.join(a.run2.rstrip('/'), 'stitched_backend.json'), 'w') as fh:
        json.dump(dict(r, run1=a.run1, run2=a.run2), fh, indent=1)


if __name__ == '__main__':
    main()
