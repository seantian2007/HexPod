"""Run scoring (Dec 18, agreed with the paper's Table I): every run reports the same separate metrics, no
composite score and no weights. Aggregated over runs as median [min, max].

  1 completion      corners reached / true corners, loop closed (y/n)
  2 corner RMSE     cm, after a rigid SE(2) least-squares alignment of all corners (PRIMARY metric)
  3 global scale    best-fit similarity scale s (map -> truth) minus 1, %
  4 wall length     RMS error in mm, raw and after the global scale (s * L); % only as a secondary column
  5 turn RMSE       deg
  6 NEES            e' C^-1 e / n with the full length covariance C (back end only), its 95% chi2 band for
                    n degrees of freedom, and the share of walls with |e / sigma| < 2
  7 ATE             cm, probe-stop poses vs the overhead video after SE(2) alignment (optional, not here)

Usage: python3 -m utils.score <run folder or backend.json> [...] [--ablation full]
"""
import argparse
import json
import math
import os
import statistics as st

import numpy as np

import x9_close


def rotate_truth(truth, start):
    """Truth json (walls from its own start wall) re-ordered so that wall `start` (a name such as 'B' or an
    index) is the run's start wall."""
    names = truth.get('names') or [chr(65 + i) for i in range(len(truth['walls']))]
    k = names.index(start) if isinstance(start, str) else int(start)
    r = lambda v: v[k:] + v[:k]
    return dict(truth, walls=r(list(truth['walls'])), turns=r(list(truth['turns'])), names=r(list(names)))


def align(P, Q, scale=False):
    """Least-squares R, t (and s) with s R P + t ~ Q. Returns (s, residuals mm)."""
    P, Q = np.asarray(P, float), np.asarray(Q, float)
    mp, mq = P.mean(0), Q.mean(0)
    A, B = P - mp, Q - mq
    U, S, Vt = np.linalg.svd(A.T @ B)
    d = np.sign(np.linalg.det(U @ Vt))
    D = np.diag([1.0, d])
    R = (U @ D @ Vt).T
    s = float((S * np.diag(D)).sum() / (A * A).sum()) if scale else 1.0
    res = np.linalg.norm((s * (R @ A.T)).T - B, axis=1)
    return s, res


def chi2_band(n, p=0.95):
    """Two-sided band of chi2(n)/n (Wilson-Hilferty), so it compares with NEES = chi2 / n."""
    z = 1.959964 if p == 0.95 else 2.575829
    f = lambda zz: (1 - 2 / (9 * n) + zz * math.sqrt(2 / (9 * n))) ** 3
    return round(f(-z), 2), round(f(z), 2)


def score(L, a, truth, closed, cov=None):
    """L (mm), a (deg, CCW +) as from x9_close.lap_polygon / backend.lap: walls 1.. of the run (wall 0 is the
    start wall, whose length is unknown). truth: the truth json, already rotated to the run's start wall.
    cov: full covariance of L (back end). Partial runs are scored over the walls they reached."""
    tL, ta, names = x9_close.truth_polygon(truth)
    n_true = len(tL)
    n = min(len(L), n_true)
    out = dict(names=names[:n], walls=n, corners_true=n_true, closed=bool(closed))
    out['corners_reached'] = n_true if closed and n == n_true else n + 1
    if n < 1:
        return out
    L, a, tL, ta = list(L[:n]), list(a[:n]), tL[:n], ta[:n]
    # corners: closed lap -> the n corners of the polygon; partial -> the n + 1 corners bounding walls 1..n
    P = x9_close.polygon_points((0, 0), 0, L, a)
    Q = x9_close.polygon_points((0, 0), 0, tL, ta)
    if closed and n == n_true:
        P, Q = P[:-1], Q[:-1]
    if len(P) >= 3:
        _, r = align(P, Q)
        out['corner_rmse_cm'] = round(float(np.sqrt((r ** 2).mean())) / 10, 1)
        s, _ = align(P, Q, scale=True)
    else:
        s = sum(tL) / sum(L)
    out['scale_pct'] = round(100 * (s - 1), 1)
    e = np.array(L) - np.array(tL)
    es = s * np.array(L) - np.array(tL)
    out['len_rms_mm'] = round(float(np.sqrt((e ** 2).mean())), 0)
    out['len_rms_mm_scaled'] = round(float(np.sqrt((es ** 2).mean())), 0)
    out['len_rms_pct'] = round(float(np.sqrt(((100 * e / np.array(tL)) ** 2).mean())), 1)
    da = [x9_close.wrap(x - t) for x, t in zip(a, ta)]
    out['turn_rmse_deg'] = round(math.sqrt(sum(v * v for v in da) / len(da)), 1) if da else None
    if cov is not None:
        C = np.asarray(cov, float)[:n, :n]
        try:
            out['nees'] = round(float(e @ np.linalg.solve(C, e)) / n, 2)
        except np.linalg.LinAlgError:
            out['nees'] = round(float(e @ np.linalg.pinv(C) @ e) / n, 2)
        out['nees_band95'] = chi2_band(n)
        sig = np.sqrt(np.maximum(np.diag(C), 1e-9))
        out['within_2sigma'] = round(float((np.abs(e / sig) < 2).mean()), 2)
    return out


KEYS = ['corners_reached', 'corner_rmse_cm', 'scale_pct', 'len_rms_mm', 'len_rms_mm_scaled', 'len_rms_pct',
        'turn_rmse_deg', 'nees', 'within_2sigma']


def aggregate(scores):
    """median [min, max] of each metric over runs (runs without the metric are left out, n given)."""
    agg = {}
    for k in KEYS:
        v = [s[k] for s in scores if s.get(k) is not None]
        if v:
            agg[k] = dict(median=round(st.median(v), 2), min=min(v), max=max(v), n=len(v))
    agg['closed'] = f"{sum(1 for s in scores if s.get('closed'))}/{len(scores)}"
    return agg


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('runs', nargs='+', help='run folders (with backend.json) or backend.json files')
    ap.add_argument('--ablation', default='full')
    a = ap.parse_args()
    scores = []
    for r in a.runs:
        p = os.path.join(r, 'backend.json') if os.path.isdir(r) else r
        res = [x for x in json.load(open(p)) if x.get('ablation') == a.ablation]
        if not res or not res[0].get('metrics'):
            print(f'{r}: no metrics for {a.ablation} (re-run python3 -m utils.backend on it)')
            continue
        m = res[0]['metrics']
        scores.append(m)
        print(os.path.basename(os.path.normpath(r)), {k: m.get(k) for k in KEYS + ['closed']})
    if len(scores) > 1:
        print('\nmedian [min, max] over', len(scores), 'runs')
        for k, v in aggregate(scores).items():
            print(f'  {k:>18}: {v}')


if __name__ == '__main__':
    main()
