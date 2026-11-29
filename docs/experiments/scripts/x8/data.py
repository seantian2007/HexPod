"""X8 data extraction shared by the X8 figures/tables (reads logs/ x8steps_*, x8_*, frame logs)."""
import csv
import json
import math
import os
import sys

import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from style import LOGS  # noqa: E402

# full-course attempts with the sweep + adaptive-drift code family (2026-11-28 16:11 onward)
ATTEMPTS = ['20261128_161113', '20261128_163441', '20261128_183719', '20261128_205751',
            '20261128_210416', '20261128_211643', '20261128_214703', '20261128_220025']
SUCCESS = ['20261128_163441', '20261128_220025']
CORNER_RUNS = ['20261127_171709', '20261127_231754', '20261128_161113',
               '20261128_163441', '20261128_220025']
# walk() feed-forward start value in force for each run (robot.DRIFT_DEG history)
DRIFT0 = {r: (12.0 if r >= '20261128_2140' else 9.0) for r in ATTEMPTS}


def sec(c):
    h, m, s = map(int, c.split(':'))
    return h * 3600 + m * 60 + s


def steps(run):
    return pd.read_csv(os.path.join(LOGS, f'x8steps_{run}.csv'))


def corners(run):
    return pd.read_csv(os.path.join(LOGS, f'x8_{run}.csv'))


def side_readings(run):
    """Chronological side-probe readings from the step log.
    Returns list of dict(t, wall, along, gap, after_strafe, drift) where drift = walk feed-forward
    in force for the walking that FOLLOWS this reading, and slip intervals between readings."""
    d = steps(run)
    t0 = sec(d['t'].iloc[0])
    drift = DRIFT0[run]
    wall = 0
    prev_along = 0
    out = []
    by_step = {}
    for _, r in d.iterrows():
        by_step.setdefault(int(r['step']), []).append(r)
    for s in sorted(by_step):
        rows = by_step[s]
        # a new wall starts when 'along' drops (settle_on_new_wall resets it)
        firsts = []
        later = []
        for r in rows:
            ev = r['ev']
            if ev in ('align',) and not pd.isna(r.get('gap')):
                firsts.append((r, float(r['gap']), False))
            elif ev == 'side_jump':
                firsts.append((r, float(r['gap']), False))
            elif ev == 'walk' and not pd.isna(r.get('gap')):
                rr = r.copy()
                rr['along'] = r['along'] - r['walked']
                firsts.append((rr, float(r['gap']), False))
            elif ev == 'gap' and not pd.isna(r.get('gap')):
                later.append((r, float(r['gap']), True))
        for r, g, aft in firsts + later:
            a = float(r['along'])
            if a + 1 < prev_along:
                wall += 1
            prev_along = a
            out.append(dict(t=sec(r['t']) - t0, wall=wall, along=a, gap=g, after_strafe=aft, step=s))
        # drift updates logged in this step apply to the walking after it
        for r in rows:
            if r['ev'] == 'drift':
                drift = float(r['drift_deg'])
            if r['ev'] == 'walk':
                a = float(r['along'])
                if a + 1 < prev_along:
                    wall += 1
                prev_along = a
        for o in out:
            o.setdefault('drift', drift)
    return out


def slip_intervals(run):
    """Residual lateral slip (deg, + = away from the wall) between consecutive side readings with
    only straight walking between them; drift = feed-forward in force during that walking."""
    rd = side_readings(run)
    res = []
    for a, b in zip(rd, rd[1:]):
        if b['wall'] != a['wall']:
            continue
        da = b['along'] - a['along']
        if da < 20:
            continue
        res.append(dict(run=run, wall='ABCDE'[a['wall']], t=b['t'], along=b['along'], dist=da,
                        dgap=b['gap'] - a['gap'], slip=math.degrees(math.atan((b['gap'] - a['gap']) / da)),
                        drift=a['drift']))
    return res


def frame(run):
    return pd.read_csv(os.path.join(LOGS, f'{run}.csv'))


def time_budget(run):
    d = frame(run)
    dt = np.diff(d.t_ms.values, append=d.t_ms.values[-1] + 20) / 1000
    pr = d.probe.values != 0
    w = d.w.abs().values > 1e-3
    vx = d.vx.abs().values   # vx = forward, vy = left in the frame log
    vy = d.vy.abs().values
    mv = (vx > 1e-3) | (vy > 1e-3)
    walk = ~pr & mv & (vx >= vy)
    strafe = ~pr & mv & (vy > vx)
    turn = ~pr & ~mv & w
    stand = ~pr & ~mv & ~w
    starts = np.flatnonzero(np.diff(pr.astype(int)) == 1)
    return dict(total=dt.sum(), probe=dt[pr].sum(), walk=dt[walk].sum(), strafe=dt[strafe].sum(),
                turn=dt[turn].sum(), stand=dt[stand].sum(), n_probe=len(starts),
                v0=float(d.v_bus.iloc[:250].mean()), v1=float(d.v_bus.iloc[-250:].mean()))


def battery(run):
    d = frame(run)
    return float(d.v_bus.iloc[:250].mean())


def corner_table():
    rows = []
    for r in CORNER_RUNS:
        for _, c in corners(r).iterrows():
            target = -90.0 if c['kind'] == 'concave' else 90.0
            rows.append(dict(run=r, n=int(c['n']), kind=c['kind'], deg=float(c['corner_deg']),
                             gyro=float(c['gyro_turn']), resid=float(c['residual']),
                             err=abs(float(c['corner_deg'])) - 90.0))
    return pd.DataFrame(rows)


def fits():
    return json.load(open(os.path.join(HERE, 'fits.json')))


def side_gaps_recon(run, odo='0.955'):
    d = json.load(open(os.path.join(HERE, f'recon_{run}_{odo}.json')))
    return np.array([(p['ext'] - 20) / 0.89 for p in d['pts'] if p['kind'] == 'L'])


if __name__ == '__main__':
    ct = corner_table()
    print(ct.to_string())
    e = ct.err.values
    print('corners n', len(e), 'mean|e|', np.abs(e).mean().round(2), 'rms', np.sqrt((e ** 2).mean()).round(2),
          'max', np.abs(e).max())
    for r in ATTEMPTS:
        print(r, 'V', round(battery(r), 2))
    for r in SUCCESS:
        tb = time_budget(r)
        print(r, {k: round(v, 1) if isinstance(v, float) else v for k, v in tb.items()})
        g = side_gaps_recon(r)
        print('  gaps n', len(g), 'in 15-40', int(((g >= 15) & (g <= 40)).sum()), 'mean', g.mean().round(1),
              'min', g.min().round(1), 'max', g.max().round(1))
    for r in ATTEMPTS:
        for s in slip_intervals(r):
            print(r[-6:], s['wall'], 'along', s['along'], 'dist', round(s['dist']), 'dgap', round(s['dgap'], 1),
                  'slip', round(s['slip'], 1), 'drift', s['drift'], 'sum', round(s['slip'] + s['drift'], 1))
