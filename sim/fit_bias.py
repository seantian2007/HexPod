"""Fit one fixed bias model of THIS robot so the sim reproduces the real experiments.

The real moves are driven the way utils/robot.py does (walk / strafe on the commanded odometry
with gyro heading hold, turn on the gyro), directly on HexSim (no threads: ~3 s per evaluation).

Bias parameters (all fixed for the robot, same for every gait):
  kp            servo stiffness, N m/rad
  bl_c/f/t      gear backlash (total play) of coxa / femur / tibia, deg
  com_x/com_y   body centre-of-mass offset, mm (+x forward, +y left)
  z_cL..z_tR    zero offsets, deg, per joint type and side (L = L1-L3, R = R1-R3)
  mu            foot-floor friction
  slope/slope_dir  floor slope (deg) and downhill direction (deg, robot frame at the start)

    python -m sim.fit_bias --eval            # nominal model vs real
    python -m sim.fit_bias --sens            # one-at-a-time sensitivity
    python -m sim.fit_bias --fit --iters 300 # random-search / coordinate fit
"""
import argparse, json, math, sys, time
import numpy as np
import mujoco
from .hexsim import HexSim, LEGS

NOMINAL = dict(kp=20.0, bl_c=0.0, bl_f=0.0, bl_t=0.0, com_x=0.0, com_y=0.0,
               z_cL=0.0, z_cR=0.0, z_fL=0.0, z_fR=0.0, z_tL=0.0, z_tR=0.0, mu=0.8,
               slope=0.0, slope_dir=0.0, soft=0.005, tau=2.2, vmax=0.0,
               tib=0.0, fem=0.0, foot_r=6.0, mu_x=0.0, mu_y=0.0, yaw_t=0.0)

# Real targets: (gait, move, amount) -> measured (fwd mm, left mm, yaw deg), sigma (fwd, left, yaw); None = not measured
TARGETS = [
    # Dec 18 overhead video (ripple, 3 trials each, sim/data/real_dec18_video.json); sigma = trial sd, at least 6 mm / 0.5 deg
    # Sean Dec 18: standing, the body bottom is ~6 cm above the carpet
    (('stand', 'height', 0), (None, None, 60.0), (None, None, 4.0)),
    (('ripple', 'walk', 300), (297, -34, 0.0), (13, 19, 1.0)),
    (('ripple', 'strafe', 150), (8, 113, 0.0), (6, 6, 1.0)),
    (('ripple', 'strafe', -150), (19, -125, 0.0), (6, 7, 1.0)),
    (('ripple', 'turn', 90), (None, None, 87.7), (None, None, 0.5)),
    (('ripple', 'turn', -90), (None, None, -87.6), (None, None, 0.5)),
    # Dec 15 16:13 ET (Sean): ripple 6 x walk(50) went exactly 300 mm, same as walk(300)
    (('ripple', 'steps', 50), (300, None, None), (15, None, None)),
    # Dec 12 exp1 (tripod, 6 x walk(50), ruler): real ~340-380 for ~290-345 commanded odometry; Dec 15 x3_odo: 370
    (('tripod', 'steps', 50), (365, None, None), (20, None, None)),
    # Dec 15 x3_odo tripod walk(300): 300 mm
    # Laps (wall following, wall on the left): the gap EKF's slip angle n = the steering phi at which
    # walk(51) calls keep the gap constant. Lap 9 ripple walls: n 10-24 (median 21), lap 4 tripod: 8-13
    # (median 11.6). So 6 x walk(51) steering phi = n should end with ~0 sideways motion.
    (('ripple', 'crab', 15.0), (None, 0.0, None), (None, 12.0, None)),
    (('tripod', 'crab', 11.6), (None, 0.0, None), (None, 12.0, None)),
    # left: tripod values tuned on the real robot before Dec 15 (X8 / laps): DRIFT_DEG 9-12 (slip right),
    # STRAFE_SCALE_L 0.77, STRAFE_SCALE_R 0.92 -> loose targets
    (('tripod', 'walk', 300), (300, -55, None), (15, 25, None)),
    (('tripod', 'strafe', 150), (None, 115, None), (None, 15, None)),
    (('tripod', 'strafe', -150), (None, -138, None), (None, 15, None)),
]

RATE = 20  # Robot stick updates per second; HexSim frames are 50 Hz


def clip(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


class Drive:
    """utils/robot.py walk / strafe / turn, on HexSim frames (sticks held between 20 Hz updates)."""
    def __init__(self, sim):
        self.s = sim

    def yaw(self):
        return self.s.true_pose()[2]

    def run(self, lx, ly, rx, n=1):
        for _ in range(n):
            self.s.frame(lx, ly, rx)

    def settle(self, extra=25):
        k = 0
        while not self.s.stopped and k < 500:
            self.s.frame(0, 0, 0); k += 1
        self.run(0, 0, 0, extra)

    def lin(self, dist, side, steer_deg=0.0):
        s = self.s
        x0, y0 = s.odo[0], s.odo[1]
        yaw0 = self.yaw(); y_unw = yaw0
        need = abs(dist)
        for _ in range(int((need / 20 + 10) * RATE)):
            done = math.hypot(s.odo[0] - x0, s.odo[1] - y0)
            if done >= need:
                break
            k = clip((need - done) / 40.0, 0.3, 1.0)
            yw = self.yaw(); d = (yaw0 - yw + 180) % 360 - 180
            rx = -clip(d / 10.0, -0.3, 0.3)
            if side:
                self.run(-math.copysign(k, dist), 0.0, rx, 50 // RATE + (1 if _ % 2 else 0) * 0)
            else:
                ly = math.copysign(k, dist)
                self.run(-abs(ly) * math.tan(math.radians(steer_deg)), ly, rx, 50 // RATE)
        self.settle()

    def turn(self, deg, tol=2.0, retry=True):
        start = self.yaw(); acc = 0.0; prev = start
        def turned():
            nonlocal acc, prev
            y = self.yaw(); acc += (y - prev + 180) % 360 - 180; prev = y
            return acc
        for _ in range(int((abs(deg) / 10 + 10) * RATE)):
            err = deg - turned()
            if abs(err) < tol:
                break
            k = clip(abs(err) / 20.0, 0.25, 1.0)
            self.run(0.0, 0.0, -math.copysign(k, err), 50 // RATE)
        self.settle()
        err = deg - turned()
        if retry and abs(err) > 3.0:
            self.turn(err, tol, retry=False)


def make_sim(gait, b, walls=None, heights=None, place_tripod=True):
    b = dict(NOMINAL, **b)
    aniso = (b['mu_x'], b['mu_y']) if b['mu_x'] > 0 else None    # carpet: friction along world x / y
    s = HexSim(gait, kp=b['kp'], friction=b['mu'], aniso=aniso, walls=walls, heights=heights,
               backlash_deg=(b['bl_c'], b['bl_f'], b['bl_t']),
               slope_deg=b['slope'], slope_dir_deg=b['slope_dir'])
    m = s.model
    bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'body')
    m.body_ipos[bid, 0] += b['com_x'] / 1000
    m.body_ipos[bid, 1] += b['com_y'] / 1000
    for leg in LEGS:                                  # real link geometry vs the firmware's IK (62/76/132)
        tb = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, f'{leg}_tibia')
        m.body_pos[tb, 0] = 0.076 + b['fem'] / 1000
        fg = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, f'{leg}_foot')
        m.geom_pos[fg, 0] = 0.132 + b['tib'] / 1000 - (b['foot_r'] - 6.0) / 1000
        m.geom_size[fg, 0] = b['foot_r'] / 1000
    fl = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, 'floor')
    m.geom_solref[fl, 0] = b['soft']
    z = np.zeros(18)
    for i, leg in enumerate(LEGS):
        side = 'L' if leg.startswith('L') else 'R'
        z[3 * i:3 * i + 3] = [b['z_c' + side], b['z_f' + side], b['z_t' + side]]
    z = z + np.array([b.get(f'z{j}', 0.0) for j in range(18)])
    s.params['zero_deg'] = z
    m.actuator_forcerange[:, 0], m.actuator_forcerange[:, 1] = -b['tau'], b['tau']
    s.params['servo_vmax'] = b['vmax'] or None
    s.reset(gait)
    if place_tripod and gait == 'tripod' and b['yaw_t']:
        s.place(0, 0, b['yaw_t'])        # tripod tests: unknown heading on the carpet
    return s


def body_delta(p0, p1):
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    c, si = math.cos(math.radians(p0[2])), math.sin(math.radians(p0[2]))
    return (c * dx + si * dy, -si * dx + c * dy, (p1[2] - p0[2] + 180) % 360 - 180)


def evaluate(b, targets=TARGETS):
    out = {}
    s = make_sim('ripple', b); Drive(s).run(0, 0, 0, 50)
    out[('stand', 'height', 0)] = (None, None, s.data.qpos[2] * 1000 - 25.0)   # body bottom above the floor, mm
    for gait in ('ripple', 'tripod'):
        s = make_sim(gait, b); d = Drive(s); d.run(0, 0, 0, 50)
        for (g, mv, amt), _, _ in targets:
            if g != gait or mv == 'height':
                continue
            p0 = s.true_pose()
            if mv == 'walk':
                d.lin(amt, False)
            elif mv == 'strafe':
                d.lin(amt, True)
            elif mv == 'turn':
                d.turn(amt)
            elif mv == 'steps':
                for _ in range(6):
                    d.lin(amt, False)
            elif mv == 'crab':                    # wall following: 6 x walk(51) steering amt deg to the left
                for _ in range(6):
                    d.lin(51.0, False, steer_deg=amt)
            out[(g, mv, amt)] = body_delta(p0, s.true_pose())
    return out


def loss(res, targets=TARGETS):
    tot, parts = 0.0, []
    for key, val, sig in targets:
        r = res[key]
        for k in range(3):
            if val[k] is not None:
                e = (r[k] - val[k]) / sig[k]
                tot += e * e
                parts.append(e)
    return tot, parts


def report(res, targets=TARGETS):
    for key, val, sig in targets:
        r = res[key]
        cells = []
        for k, nm in enumerate(('fwd', 'left', 'yaw')):
            if r[k] is None:
                continue
            cells.append(f'{nm} {r[k]:+7.1f}' + (f' (real {val[k]:+6.1f})' if val[k] is not None else ' ' * 14))
        print(f'{key[0]:6s} {key[1]:6s} {key[2]:+6.0f}  ' + '  '.join(cells))


def _ev(b):
    return evaluate(b)


def sensitivity(base, steps, procs=4):
    from multiprocessing import Pool
    cases = [dict(base)] + [dict(base, **{k: base[k] + dv}) for k, dv in steps.items()]
    with Pool(procs) as pool:
        rs = pool.map(_ev, cases)
    r0 = rs[0]
    keys = [t[0] for t in TARGETS]
    print('param   d     ' + ' '.join(f'{k[0][0]}{k[1][:2]}{k[2]:+.0f}' .ljust(17) for k in keys))
    for (k, dv), r in zip(steps.items(), rs[1:]):
        print(f'{k:6s}{dv:+5.1f}  ' + ' '.join(f'{r[q][0]-r0[q][0]:+5.0f}{r[q][1]-r0[q][1]:+5.0f}{r[q][2]-r0[q][2]:+5.1f} ' for q in keys))


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--eval', action='store_true')
    ap.add_argument('--set', default='', help='k=v,k=v overrides of NOMINAL')
    ap.add_argument('--sens', action='store_true')
    ap.add_argument('--sens2', action='store_true')
    a = ap.parse_args()
    b = dict(NOMINAL)
    for kv in filter(None, a.set.split(',')):
        k, v = kv.split('='); b[k] = float(v)
    if a.sens or a.sens2:
        sensitivity(b, dict(kp=20, bl_c=2, bl_f=2, bl_t=2, com_x=20, com_y=20, z_cL=3, z_cR=3, z_fL=3, z_fR=3,
                            z_tL=3, z_tR=3, mu=-0.3, soft=0.015)) if not a.sens2 else sensitivity(b, dict(tib=-10, fem=-10, foot_r=6, tib_=0) if False else dict(tib=-10, fem=-10, foot_r=6))
        sys.exit()
    t = time.time(); res = evaluate(b); L, _ = loss(res)
    report(res); print(f'loss {L:.1f}  ({time.time() - t:.1f} s)')
