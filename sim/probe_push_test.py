"""How far one physical wall probe moves the standing body (SIM_PROBE_FN = contact force threshold, N). python -m sim.probe_push_test"""
import sys, json, numpy as np

from .fit_bias import make_sim
from .mj_link import ProbeMotion
B = json.load(open('sim/data/fit_cma_run2_final.json')); B = B.get('params', B)
for gait in ('ripple', 'tripod'):
  for side, gap in (('L', 40), ('F', 40), ('A', 40), ('G', 40), ('L', 300)):
    # wall on the left at y = 260 + gap (toe at 260.4), or ahead at x = 225 + gap
    if side in ('L', 'A', 'P'):
        walls = [((-1500, 260.4 + gap), (1500, 260.4 + gap))]
    else:
        walls = [((225.5 + gap, -1500), (225.5 + gap, 1500))]
    s = make_sim(gait, B, walls=walls, place_tripod=False)
    for _ in range(30): s.frame(0, 0, 0)
    p0 = s.true_pose()
    pm = ProbeMotion(side, 95, 50 if side in 'LAP' else 30, 75)
    n = 0
    while True:
        t = pm.next(s)
        if t is None: break
        s.frame(0, 0, 0, override=(pm.leg, t)); n += 1
    for _ in range(25): s.frame(0, 0, 0)
    p1 = s.true_pose()
    print(gait, side, 'gap', gap, 'contact', pm.contact, 'frames', n, 'body moved (x,y,yaw)', np.round(p1 - p0, 2))
