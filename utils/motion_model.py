"""Translation mean and covariance from the offline MuJoCo motion table."""

import json
import math
import os

import numpy as np


def sim_table(gait, path=None):
    """Per-gait sim motion model: walk residual per mm vs steering phi, strafe / back-up ratios."""
    if path is None:
        path = os.path.join(os.path.dirname(os.path.dirname(__file__)), 'sim', 'data', 'sim_motion_table.json')
    with open(path, encoding='utf-8') as table:
        return json.load(table)[gait]


def sim_move(T, bx, by, action=None):
    """Commanded body-frame translation (bx, by) -> (sim mean move, 2x2 covariance), body frame."""
    if math.hypot(bx, by) <= 1e-9:
        return np.zeros(2), np.zeros((2, 2))
    if action == 'walk' or (action is None and bx > 0 and bx >= abs(by) * 0.3):
        D = math.hypot(bx, by)
        phi = math.degrees(math.atan2(by, bx))
        tab = T['walk']
        ps = [t['phi'] for t in tab]
        phi_c = min(max(phi, ps[0]), ps[-1])
        a = np.interp(phi_c, ps, [t['along'] for t in tab]); c = np.interp(phi_c, ps, [t['across'] for t in tab])
        sa = np.interp(phi_c, ps, [t['sd_along'] for t in tab]); sc = np.interp(phi_c, ps, [t['sd_across'] for t in tab])
        e = np.array([bx, by]) / D; ep = np.array([-e[1], e[0]])
        mean = np.array([bx, by]) + D * (a * e + c * ep)
        R = np.column_stack([e, ep])
        cov = R @ np.diag([sa ** 2, sc ** 2]) @ R.T * (D / 51.0)
        return mean, cov
    if action == 'back' or (action is None and bx < 0 and abs(bx) >= abs(by)):
        k = T['back']; D = abs(bx)
        return np.array([bx * k['ratio'], (by if action == 'back' else 0.0) + D * k['cross_per_mm']]), np.diag([k['sd'] ** 2, k['sd'] ** 2]) * (D / 51.0)
    k = T['strafe_left'] if by > 0 else T['strafe_right']; D = abs(by)
    return np.array([(bx if action == 'strafe' else 0.0) + D * k['cross_per_mm'], by * k['ratio']]), np.diag([k['sd'] ** 2, k['sd'] ** 2]) * (D / 51.0)
