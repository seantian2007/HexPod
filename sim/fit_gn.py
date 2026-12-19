"""Regularized Gauss-Newton fit of the bias model to the real targets (sim/fit_bias.py).

Each parameter has a prior (mean, sd); residuals are (sim - real)/sigma for every measured number.
The Jacobian is taken by finite differences, in parallel.

    python -m sim.fit_gn --iters 4 --out sim/data/fit_gn.json
"""
import argparse, json, time
import numpy as np
from multiprocessing import Pool
from .fit_bias import NOMINAL, TARGETS, evaluate, loss, report

# parameter: (prior mean, prior sd, finite-difference step, lo, hi)
PRIOR = {
    'kp': (30.0, 15.0, 5.0, 8.0, 80.0),
    'bl_c': (1.0, 2.0, 1.0, 0.0, 6.0),
    'bl_f': (1.0, 2.0, 1.0, 0.0, 6.0),
    'bl_t': (1.0, 2.0, 1.0, 0.0, 6.0),
    'com_x': (0.0, 15.0, 10.0, -40, 40),
    'com_y': (0.0, 15.0, 10.0, -40, 40),
    'mu_x': (0.6, 0.4, 0.1, 0.05, 1.5),
    'mu_y': (0.6, 0.4, 0.1, 0.05, 1.5),
    'tib': (0.0, 10.0, 3.0, -25, 15),
    'yaw_t': (0.0, 60.0, 20.0, -180, 180),
    **{f'z{j}': (0.0, 3.0, 2.0, -12, 12) for j in range(18)},
}


def resid(b):
    res = evaluate(b)
    _, parts = loss(res)
    pri = [(b[k] - m) / sd for k, (m, sd, *_rest) in PRIOR.items()]
    return np.array(parts), np.array(pri), res


def _r(b):
    return resid(b)[0]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--iters', type=int, default=4)
    ap.add_argument('--procs', type=int, default=4)
    ap.add_argument('--out', default='sim/data/fit_gn.json')
    ap.add_argument('--start', default=None, help='json with a parameter dict to start from')
    ap.add_argument('--seed', type=int, default=0, help='random start for the zero offsets')
    a = ap.parse_args()
    keys = list(PRIOR)
    b = dict(NOMINAL)
    for k in keys:
        b[k] = PRIOR[k][0]
    if a.start:
        b.update(json.load(open(a.start))['params'])
    if a.seed:
        rng = np.random.default_rng(a.seed)
        for j in range(18):
            b[f'z{j}'] = rng.normal(0, 3.0)
    lam = 1.0
    with Pool(a.procs) as pool:
        for it in range(a.iters):
            t = time.time()
            r0, p0, res0 = resid(b)
            cost0 = r0 @ r0 + p0 @ p0
            cases = []
            for k in keys:
                bb = dict(b); bb[k] = b[k] + PRIOR[k][2]; cases.append(bb)
            rs = pool.map(_r, cases)
            J = np.stack([(r - r0) / PRIOR[k][2] for r, k in zip(rs, keys)], 1)       # data rows
            Jp = np.diag([1 / PRIOR[k][1] for k in keys])                               # prior rows
            x = np.array([b[k] for k in keys])
            best = None
            for lam_try in (lam, lam * 4, lam * 16):
                A = J.T @ J + Jp.T @ Jp + lam_try * np.diag(np.diag(J.T @ J + Jp.T @ Jp))
                g = J.T @ r0 + Jp.T @ p0
                dx = -np.linalg.solve(A, g)
                xn = np.clip(x + dx, [PRIOR[k][3] for k in keys], [PRIOR[k][4] for k in keys])
                bn = dict(b, **dict(zip(keys, xn)))
                r1, p1, res1 = resid(bn)
                c1 = r1 @ r1 + p1 @ p1
                if c1 < cost0:
                    best = (bn, c1, res1, lam_try); break
            if best is None:
                lam *= 16
                print(f'iter {it}: no improvement (cost {cost0:.1f}), lambda -> {lam}', flush=True)
                continue
            b, c1, res1, lam_used = best
            lam = max(lam_used / 4, 0.05)
            print(f'iter {it}: cost {cost0:.1f} -> {c1:.1f}  ({time.time() - t:.0f} s)', flush=True)
            print('  ' + ' '.join(f'{k}={b[k]:.2f}' for k in keys), flush=True)
            json.dump({'params': {k: b[k] for k in keys}, 'cost': c1,
                       'res': {'|'.join(map(str, k)): v for k, v in res1.items()}}, open(a.out, 'w'), indent=1)
    report(evaluate(b))


if __name__ == '__main__':
    main()
