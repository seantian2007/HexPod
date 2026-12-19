"""CMA-ES fit of the bias model (sim/fit_bias.py), parameter priors from sim/fit_gn.PRIOR.
The sim is not smooth in its parameters (contacts), so finite-difference Gauss-Newton stalls;
CMA-ES only needs costs. Cost = sum of squared normalized residuals + prior terms.

    python -m sim.fit_cma --iters 80 --out sim/data/fit_cma.json
"""
import argparse, json, time
import numpy as np
import cma
from multiprocessing import Pool
from .fit_bias import NOMINAL, evaluate, loss, report
from .fit_gn import PRIOR

KEYS = list(PRIOR)


def to_b(x):
    b = dict(NOMINAL)
    for k, v in zip(KEYS, x):
        m, sd, _, lo, hi = PRIOR[k]
        b[k] = float(np.clip(m + sd * v, lo, hi))     # x is in prior-sd units
    return b


def cost(x):
    b = to_b(x)
    try:
        res = evaluate(b)
    except Exception:
        return 1e6
    L, _ = loss(res)
    return L + float(np.sum(np.asarray(x) ** 2))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--iters', type=int, default=80)
    ap.add_argument('--popsize', type=int, default=16)
    ap.add_argument('--sigma', type=float, default=0.8)
    ap.add_argument('--procs', type=int, default=4)
    ap.add_argument('--out', default='sim/data/fit_cma.json')
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--start', default=None, help='json with params to start from')
    a = ap.parse_args()
    x0 = np.zeros(len(KEYS))
    if a.start:
        st = json.load(open(a.start))['params']
        x0 = np.array([(st[k] - PRIOR[k][0]) / PRIOR[k][1] for k in KEYS])
    es = cma.CMAEvolutionStrategy(x0, a.sigma,
                                  {'popsize': a.popsize, 'seed': a.seed, 'verbose': -9})
    best = (1e9, None)
    with Pool(a.procs) as pool:
        for it in range(a.iters):
            t = time.time()
            X = es.ask()
            C = pool.map(cost, X)
            es.tell(X, C)
            i = int(np.argmin(C))
            if C[i] < best[0]:
                best = (C[i], X[i])
                b = to_b(best[1])
                json.dump({'cost': best[0], 'params': {k: b[k] for k in KEYS}}, open(a.out, 'w'), indent=1)
            print(f'iter {it}: best {best[0]:.1f}  gen min {min(C):.1f} median {np.median(C):.1f}  ({time.time() - t:.0f} s)',
                  flush=True)
    b = to_b(best[1])
    print(' '.join(f'{k}={b[k]:.2f}' for k in KEYS))
    report(evaluate(b))


if __name__ == '__main__':
    main()
