"""Sim motion model for the back end / EKF: per gait, what one mm of commanded motion really does,
from the simulated calls of sim/nn_dataset.py (random floors around the fitted bias model).

Walk calls: residual per mm walked as a function of the steering angle phi (deg, + = toward the wall on the
left), mean and sd; strafes (left / right) and back-ups: ratio per mm. Variance is per call of ~51 mm and is
scaled with distance (independent calls).

    python -m sim.motion_table sim/data/nn_dataset.json   ->  sim/data/sim_motion_table.json
"""
import argparse
import json, math
from pathlib import Path
import numpy as np

PHI = list(range(-10, 50, 5))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset', type=Path)
    parser.add_argument('--out', type=Path, default=Path('sim/data/sim_motion_table.json'))
    args = parser.parse_args()
    rows = json.loads(args.dataset.read_text())
    out = {}
    for gait in ('ripple', 'tripod'):
        R = [r for r in rows if r['gait'] == gait]
        walks = [r for r in R if r['move'] in ('walk', 'steer') and r['cx'] > 20]
        if not walks:
            raise ValueError(f'no usable {gait} walk calls in {args.dataset}')
        phi = np.array([math.degrees(math.atan2(r['cy'], r['cx'])) for r in walks])
        D = np.array([math.hypot(r['cx'], r['cy']) for r in walks])
        # residual in the commanded direction frame: along / across the commanded motion, per mm
        res = []
        for r, p in zip(walks, phi):
            c, s = math.cos(math.radians(p)), math.sin(math.radians(p))
            ex, ey = r['tx'] - r['cx'], r['ty'] - r['cy']
            res.append((c * ex + s * ey, -s * ex + c * ey))
        res = np.array(res) / D[:, None]
        tab = []
        for p in PHI:
            w = np.exp(-0.5 * ((phi - p) / 4.0) ** 2)          # kernel average over steering
            if w.sum() < 5:
                continue
            m = (w[:, None] * res).sum(0) / w.sum()
            v = (w[:, None] * (res - m) ** 2).sum(0) / w.sum()
            tab.append(dict(phi=p, along=m[0], across=m[1], sd_along=math.sqrt(v[0]) * 51.0,
                            sd_across=math.sqrt(v[1]) * 51.0, n=float(w.sum())))
        def ratio(sel, key):
            x = [r for r in R if sel(r)]
            if not x:
                return None
            c = np.array([r['c' + key] for r in x]); t = np.array([r['t' + key] for r in x])
            o = np.array([r['tx' if key == 'y' else 'ty'] - r['cx' if key == 'y' else 'cy'] for r in x])
            k = (t / c)
            return dict(ratio=float(np.median(k)), sd=float(np.std(t - np.median(k) * c) / math.sqrt(np.mean(np.abs(c)) / 51.0)),
                        cross_per_mm=float(np.median(o / np.abs(c))), n=len(x))
        if not tab:
            raise ValueError(f'not enough {gait} samples for any steering bin')
        out[gait] = dict(walk=tab,
                         strafe_left=ratio(lambda r: r['move'] == 'strafe' and r['cy'] > 0, 'y'),
                         strafe_right=ratio(lambda r: r['move'] == 'strafe' and r['cy'] < 0, 'y'),
                         back=ratio(lambda r: r['move'] == 'back', 'x'))
        if any(out[gait][key] is None for key in ('strafe_left', 'strafe_right', 'back')):
            raise ValueError(f'{gait} requires nonzero left strafe, right strafe, and backward samples')
        print(gait, json.dumps(out[gait]['walk'][::2], default=lambda v: round(v, 3))[:600])
        print('  strafe L', out[gait]['strafe_left'], '\n  strafe R', out[gait]['strafe_right'], '\n  back', out[gait]['back'])
    args.out.write_text(json.dumps(out, indent=1) + '\n')


if __name__ == '__main__':
    main()
