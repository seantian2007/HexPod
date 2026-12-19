"""Noise floor: the same world and the same commands run 3 times with different servo jitter.
The spread of the per-call residual across replicates is what no model can predict.

    python -m sim.nn_noise --episodes 24
"""
import argparse, json
import numpy as np
from multiprocessing import Pool
from .nn_dataset import episode


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--episodes', type=int, default=24)
    ap.add_argument('--calls', type=int, default=24)
    ap.add_argument('--reps', type=int, default=3)
    a = ap.parse_args()
    jobs = [(5000 + e, a.calls, r) for e in range(a.episodes) for r in range(a.reps)]
    with Pool(4) as p:
        res = p.map(episode, jobs)
    R = {}
    for (seed, _, r), rows in zip(jobs, res):
        for x in rows:
            R.setdefault((seed, x['k']), []).append((x['tx'] - x['cx'], x['ty'] - x['cy'], x['move'], x['amt']))
    dev, dev_w = [], []
    for key, v in R.items():
        if len({(m, round(am, 6)) for _, _, m, am in v}) != 1:
            continue                       # commands diverged (should not happen)
        arr = np.array([[a_, b_] for a_, b_, _, _ in v])
        d = arr - arr.mean(0)
        dev += list(d * np.sqrt(len(v) / (len(v) - 1)))
        if v[0][2] in ('walk', 'steer', 'long'):
            dev_w += list(d * np.sqrt(len(v) / (len(v) - 1)))
    dev, dev_w = np.array(dev), np.array(dev_w)
    out = {'noise_sd_all': np.sqrt((dev ** 2).mean(0)).tolist(), 'noise_sd_walk': np.sqrt((dev_w ** 2).mean(0)).tolist(),
           'n_keys': len(R)}
    print(out)
    json.dump(out, open('sim/data/nn_noise.json', 'w'), indent=1)


if __name__ == '__main__':
    main()
