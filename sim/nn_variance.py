"""Variance decomposition of the per-call motion residual (true - commanded) on the simulated dataset.

How much of the residual can be predicted from
  L1 command only (gait, move, amount, steer)            = the best any fixed-parameter model can do
  L2 + this call's measurements (gyro, accelerometer, servo effort)
  L3 + the earlier calls of the same run (what a GRU could accumulate)
  L4 command + the true floor/robot parameters (oracle) = a simulator that knows the floor
  L5 everything
Gradient-boosted trees, 5-fold cross-validation grouped by episode (a test run's floor is never seen in training).

    python -m sim.nn_variance sim/data/nn_dataset.json
"""
import json, math, sys
import numpy as np
from sklearn.ensemble import HistGradientBoostingRegressor
from sklearn.model_selection import GroupKFold
from .nn_dataset import MOVES, MEAS_NAMES


def build(rows):
    rows = sorted(rows, key=lambda r: (r['ep'], r['k']))
    C, M, H, O, Y, G, mv = [], [], [], [], [], [], []
    prev = {}
    for r in rows:
        meas = np.array(r['meas'], float)
        yres = meas[1] - r['cyaw']                     # yaw residual the gyro measures
        cmd = [r['gait'] == 'tripod', *[r['move'] == m for m in MOVES], r['amt'], r['steer'], r['cx'], r['cy'], r['cyaw']]
        m_row = [*meas, yres]
        st = prev.get(r['ep'])
        if st is None or r['k'] == 0:
            hist = [np.nan] * (len(m_row) * 2 + 3) + [0]
        else:
            n, s, last, ywalk, nwalk = st
            hist = [*(s / n), *last, (ywalk / nwalk if nwalk else np.nan), nwalk, n, n]
        f, rb = r['floor'], r['robot']
        a = math.radians(2 * (r['yaw0'] % 180))        # carpet axes relative to the heading (period 180)
        sd = math.radians(f['slope_dir'] - r['yaw0'])
        orc = [(f['mu_x'] + f['mu_y']) / 2, (f['mu_x'] - f['mu_y']) * math.cos(a), (f['mu_x'] - f['mu_y']) * math.sin(a),
               f['soft'], f['slope'] * math.cos(sd), f['slope'] * math.sin(sd), rb['k_bl'], rb['k_kp']]
        C.append(cmd); M.append(m_row); H.append(hist); O.append(orc)
        Y.append([r['tx'] - r['cx'], r['ty'] - r['cy']]); G.append(r['ep']); mv.append(r['move'])
        # update the run's history with this call's measurements
        if st is None or r['k'] == 0:
            st = [0, np.zeros(len(m_row)), None, 0.0, 0]
        st[0] += 1; st[1] = st[1] + np.array(m_row); st[2] = list(m_row)
        if r['move'] in ('walk', 'steer', 'long'):
            st[3] += yres / max(abs(r['cx']), 1) * 50; st[4] += 1    # yaw drift per 50 mm walked
        prev[r['ep']] = st
    return (np.array(C, float), np.array(M, float), np.array(H, float), np.array(O, float),
            np.array(Y, float), np.array(G), np.array(mv))


def cv_pred(X, y, groups):
    pred = np.zeros_like(y)
    for tr, te in GroupKFold(5).split(X, y, groups):
        m = HistGradientBoostingRegressor(max_iter=400, learning_rate=0.05, max_leaf_nodes=31,
                                          l2_regularization=1.0, random_state=0)
        m.fit(X[tr], y[tr]); pred[te] = m.predict(X[te])
    return pred


def main():
    rows = json.load(open(sys.argv[1]))
    C, M, H, O, Y, G, mv = build(rows)
    sets = {'L1 command': [C], 'L2 +measurements': [C, M], 'L3 +run history (GRU)': [C, M, H],
            'L4 command+floor oracle': [C, O], 'L5 everything': [C, M, H, O]}
    out = {'n_calls': len(Y), 'n_episodes': int(len(set(G)))}
    masks = {'all': np.ones(len(Y), bool), 'walk-type': np.isin(mv, ['walk', 'steer', 'long']),
             'strafe': mv == 'strafe', 'turn': mv == 'turn'}
    print(f"{len(Y)} calls, {len(set(G))} episodes")
    for nm, mk in masks.items():
        rms0 = np.sqrt((Y[mk] ** 2).mean(0))
        print(f"\n[{nm}] n={mk.sum()}  raw residual rms (IK error): fwd {rms0[0]:.1f}  left {rms0[1]:.1f} mm")
        out[nm] = {'n': int(mk.sum()), 'rms_ik': rms0.tolist()}
    for name, parts in sets.items():
        X = np.hstack(parts)
        P = np.column_stack([cv_pred(X, Y[:, j], G) for j in range(2)])
        for nm, mk in masks.items():
            e = Y[mk] - P[mk]
            rms = np.sqrt((e ** 2).mean(0))
            r2 = 1 - (e ** 2).sum(0) / ((Y[mk] - Y[mk].mean(0)) ** 2).sum(0)
            out[nm][name] = {'rms': rms.tolist(), 'r2': r2.tolist()}
        a = out['all'][name]; w = out['walk-type'][name]
        print(f"{name:28s} all: rms {a['rms'][0]:5.1f}/{a['rms'][1]:5.1f}  R2 {a['r2'][0]:.2f}/{a['r2'][1]:.2f}   "
              f"walk-type: rms {w['rms'][0]:5.1f}/{w['rms'][1]:5.1f}  R2 {w['r2'][0]:.2f}/{w['r2'][1]:.2f}")
    json.dump(out, open(sys.argv[1].replace('.json', '_variance.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
