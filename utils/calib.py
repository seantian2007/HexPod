"""Calibration results shared by the Dec 12 scripts, kept in code/calib/ (small JSON files, in git).

  calib/slope_model.json   exp1_slope_cal.py:  walk scale s = A + B * theta (theta = floor slope, deg
                           downhill ahead), sigma = scatter of single trials around the line
  calib/probe_gain.json    exp2_corner_cal.py --ruler: front / rear probe line ext = a * gap + b

exp3 / exp4 / the back end load them; if a file is missing they use the values in utils/robot.py
(slope: SCALE_S0 / SCALE_K) and x8_follow.py (front probe: FRONT_SLOPE / FRONT_OFFSET).
"""
import json
import os
import time

import utils.robot as robot

CALIB_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'calib')
FRONT_DEFAULT = dict(a=1.0, b=27.0)          # x8_follow FRONT_SLOPE / FRONT_OFFSET (X8a, 2026-11-27)
SLOPE_SIGMA_DEFAULT = 0.06                   # trial-to-trial scatter around the line (X8 roundtrip ~6 %)


def _path(name):
    return os.path.join(CALIB_DIR, name)


def load(name):
    try:
        with open(_path(name)) as fh:
            return json.load(fh)
    except FileNotFoundError:
        return None


def save(name, obj):
    os.makedirs(CALIB_DIR, exist_ok=True)
    obj = dict(obj, saved=time.strftime('%Y-%m-%d %H:%M:%S'))
    with open(_path(name), 'w') as fh:
        json.dump(obj, fh, indent=1)
    return _path(name)


def slope_model():
    """dict(A, B, sigma, source). From calib/slope_model.json, else utils/robot.py."""
    m = load('slope_model.json')
    if m:
        return dict(A=m['A'], B=m['B'], sigma=m.get('sigma', SLOPE_SIGMA_DEFAULT), source='calib/slope_model.json')
    return dict(A=robot.SCALE_S0, B=robot.SCALE_K, sigma=SLOPE_SIGMA_DEFAULT, source='utils/robot.py')


NO_PRIOR = True   # Dec 15 (Sean): no calibration before a run. No slope model, probe slopes = 1 (geometry).
NO_PRIOR_MODEL = dict(A=1.0, B=0.0, sigma=0.30, source='none: no prior calibration (Dec 15), raw odometry')


def apply_slope_model():
    """Make Robot.odo_scale() use the calibrated A, B (and the IMU tilt offset measured with them).
    Returns the model used. NO_PRIOR: none (raw odometry, a weak prior around 1 for the back end)."""
    if NO_PRIOR:
        return dict(NO_PRIOR_MODEL)
    m = slope_model()
    robot.SCALE_S0, robot.SCALE_K = m['A'], m['B']
    raw = load('slope_model.json') or {}
    if raw.get('tilt_b'):
        robot.TILT_B = tuple(raw['tilt_b'])
        m['tilt_b'] = robot.TILT_B
    return m


R3_PROVISIONAL_A = 1.30


def probe_gain():
    """dict(front=dict(a, b), rear=dict(a, b), rear_r3=dict(a, b), source). rear_r3 (R3's backward probe,
    Dec 13) is the L3 rear line until exp2_corner_cal.py rear --rear-probe B --ruler fits its own."""
    g = load('probe_gain.json') or {}
    out = dict(front=dict(FRONT_DEFAULT), rear=dict(FRONT_DEFAULT), source='defaults (x8_follow front line)')
    for k in ('front', 'rear'):
        if g.get(k):
            out[k] = dict(a=g[k]['a'], b=g[k]['b'])
            out['source'] = 'calib/probe_gain.json'
    # not fitted yet: a provisional line from lap 2 (Dec 13, run 000122). The forward moves of the 4 rear (R3)
    # blocks gave d(ext)/d(odo) 1.23 where the front blocks gave s_fwd 0.95 on the same floor -> a ~1.30;
    # the L3 line (0.62) that lap 2 used made every R3 gap ~2x too big. Fit it: exp2_corner_cal.py rear --rear-probe B --ruler
    out['rear_r3'] = (dict(a=g['rear_r3']['a'], b=g['rear_r3']['b']) if g.get('rear_r3')
                      else dict(a=R3_PROVISIONAL_A, b=out['rear']['b'], provisional=True))
    if NO_PRIOR:   # keep each line's offset (where gap 0 is), drop the fitted slope: 1 mm of toe per mm
        for k in ('front', 'rear', 'rear_r3'):
            out[k] = dict(a=1.0, b=out[k]['b'])
        out['source'] += '; slopes set to 1 (no prior calibration, Dec 15)'
    return out
