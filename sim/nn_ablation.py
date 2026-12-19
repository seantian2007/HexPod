"""Which measurements carry the information, and how much data the learned model needs.

    python -m sim.nn_ablation sim/data/nn_dataset.json
"""
import json, sys
import numpy as np
from sklearn.ensemble import HistGradientBoostingRegressor
from sklearn.model_selection import GroupKFold
from .nn_variance import build, cv_pred
from .nn_dataset import MEAS_NAMES

NAMES = MEAS_NAMES + ['yaw_res']


def score(X, Y, G, mk):
    P = np.column_stack([cv_pred(X, Y[:, j], G) for j in range(2)])
    e = Y[mk] - P[mk]
    return np.sqrt((e ** 2).mean(0)).round(2).tolist()


def main():
    rows = json.load(open(sys.argv[1]))
    C, M, H, O, Y, G, mv = build(rows)
    mk = np.isin(mv, ['walk', 'steer', 'long'])
    idx = {n: i for i, n in enumerate(NAMES)}
    groups = {
        'gyro': ['gyro_dyaw', 'gyro_z_sd', 'gyro_x_rms', 'gyro_y_rms', 'yaw_res'],
        'gyro yaw only': ['gyro_dyaw', 'yaw_res'],
        'accelerometer': ['acc_x', 'acc_y', 'acc_z', 'acc_x_sd', 'acc_y_sd', 'acc_z_sd'],
        'servo effort (current)': ['eff_mean', 'eff_sd', 'eff_p95'],
        'duration': ['dur'],
        'IMU (gyro+acc)': ['gyro_dyaw', 'gyro_z_sd', 'gyro_x_rms', 'gyro_y_rms', 'yaw_res',
                           'acc_x', 'acc_y', 'acc_z', 'acc_x_sd', 'acc_y_sd', 'acc_z_sd'],
    }
    out = {'command only': score(C, Y, G, mk)}
    for g, cols in groups.items():
        out['cmd + ' + g] = score(np.hstack([C, M[:, [idx[c] for c in cols]]]), Y, G, mk)
        print(g, out['cmd + ' + g], flush=True)
    # learning curve for command + all measurements: train on n episodes, test on held-out 96
    X = np.hstack([C, M]); eps = np.unique(G); rng = np.random.default_rng(0); rng.shuffle(eps)
    test = np.isin(G, eps[:96]); curve = {}
    for n in (10, 25, 50, 100, 200, 384):
        tr = np.isin(G, eps[96:96 + n])
        P = []
        for j in range(2):
            m = HistGradientBoostingRegressor(max_iter=400, learning_rate=0.05, max_leaf_nodes=31,
                                              l2_regularization=1.0, random_state=0).fit(X[tr], Y[tr, j])
            P.append(m.predict(X[test]))
        e = Y[test & mk] - np.column_stack(P)[mk[test]]
        curve[n] = np.sqrt((e ** 2).mean(0)).round(2).tolist()
        print('episodes', n, 'calls', int(tr.sum()), curve[n], flush=True)
    out['learning_curve_walk_rms'] = curve
    json.dump(out, open(sys.argv[1].replace('.json', '_ablation.json'), 'w'), indent=1)
    print(out)


if __name__ == '__main__':
    main()
