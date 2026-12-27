"""MuJoCo hexapod simulator driven by the same gait + IK as the real robot.

One call of HexSim.frame() = one 20 ms frame of firmware/hexapod/hexapod.ino (case RUN):
    sticks -> CommandShaper -> Walker.step -> body_ik -> clamp to MAX_STEP -> servo targets
    -> commanded odometry
and then 20 physics steps of 1 ms in MuJoCo. So the robot in the sim gets exactly the joint
targets the ESP32 would send; only the physics in between is new.

Run from the repo root (the folder with constants.py):  python -m sim.run_walk
"""
import math
import os

import mujoco
import numpy as np

from utils.walker import Walker
from utils.body_ik import body_ik

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL_PATH = os.path.join(HERE, 'hexapod.xml')

DT = 0.02                    # s, one control frame (50 Hz, same as the ESP32)
JOINT_SPEED_LIMIT = 150.0    # deg/s, firmware command.h
MAX_STEP = JOINT_SPEED_LIMIT * DT    # deg per frame (hexapod.ino clamp_frame)
SWING_H = 30.0               # mm, hexapod.ino BODY_HEIGHT
W_CAP = 21.0                 # deg/s, command.h

# firmware command.cpp GAIT_CFG: (period T s, v factor, w factor)
GAIT_CFG = {
    'tripod': (2.5, 0.38, 0.15),
    'ripple': (3.0, 0.16, 0.075),
    'wave':   (6.0, 0.075, 0.035),
}
GAIT_BETA = {'tripod': 0.5, 'ripple': 2 / 3, 'wave': 5 / 6}

LEGS = ['R1', 'R2', 'R3', 'L1', 'L2', 'L3']
HOME_DEG = np.tile([0.0, 30.0, 105.0], 6)


class CommandShaper:
    """Python copy of firmware/hexapod/src/core/command.cpp: sticks -> (vx, vy, w)."""

    def __init__(self, gait):
        T, fv, fw = GAIT_CFG[gait]
        self.v_max = fv * JOINT_SPEED_LIMIT
        self.w_max = min(fw * JOINT_SPEED_LIMIT, W_CAP)
        self.accel = 31.0 / (GAIT_BETA[gait] * T / 2.0)
        self.last = np.zeros(3)

    def shape(self, lx, ly, rx, dt=DT):
        c = np.array([ly * self.v_max, -lx * self.v_max, -rx * self.w_max])
        lim = math.hypot(c[0], c[1]) / self.v_max + abs(c[2]) / self.w_max
        if lim > 1.0:
            c /= lim
        step = np.array([1.0, 1.0, self.w_max / self.v_max]) * self.accel * dt
        self.last = self.last + np.clip(c - self.last, -step, step)
        return self.last.copy()


def yaw_of(quat):
    w, x, y, z = quat
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def build_model(model_path=MODEL_PATH, walls=None, wall_t=20.0, wall_h=150.0, heights=None, aniso=None):
    """The robot model, plus walls as boxes if given. walls: [((x0, y0), (x1, y1)), ...] in mm, world
    frame; each box sits on the LEFT of its segment's direction (the course files put the room on
    the right, the robot walks with the wall on its left). heights: {wall index: mm}."""
    if not walls and not aniso:
        return mujoco.MjModel.from_xml_path(model_path)
    spec = mujoco.MjSpec.from_file(model_path)
    collide_links = os.environ.get('SIM_LINK_WALLS') == '1'
    if collide_links:
        for geom in spec.geoms:
            if geom.name.endswith(('_link', '_servo')):
                geom.contype = 2           # only walls accept this collision group
                geom.conaffinity = 0
    if aniso:      # (mu1, mu2): explicit foot-floor contact pairs with two tangential friction coefficients
        for leg in LEGS:
            pr = spec.add_pair()
            pr.geomname1, pr.geomname2 = f'{leg}_foot', 'floor'
            pr.condim = 3
            pr.friction = [aniso[0], aniso[1], 0.005, 0.0001, 0.0001]
            pr.solref = [0.005, 1]
            pr.solimp = [0.95, 0.99, 0.001, 0.5, 2]
    for i, ((x0, y0), (x1, y1)) in enumerate(walls or []):
        L = math.hypot(x1 - x0, y1 - y0)
        if L < 1e-6:
            continue
        ux, uy = (x1 - x0) / L, (y1 - y0) / L
        h = (heights or {}).get(i, wall_h)
        g = spec.worldbody.add_geom()
        g.name = f'wall_{i}'
        if collide_links:
            g.conaffinity = 3
        g.type = mujoco.mjtGeom.mjGEOM_BOX
        g.size = [(L + wall_t) / 2000, wall_t / 2000, h / 2000]       # overlap the corners a little
        g.pos = [((x0 + x1) / 2 - uy * wall_t / 2) / 1000, ((y0 + y1) / 2 + ux * wall_t / 2) / 1000, h / 2000]
        a = math.atan2(uy, ux)
        g.quat = [math.cos(a / 2), 0, 0, math.sin(a / 2)]
        g.rgba = [0.55, 0.5, 0.45, 1]
        g.friction = [0.5, 0.005, 0.0001]
    return spec.compile()


# Spread of the parameters we have not measured. HexSim(randomize=rng) draws one value of each;
# the defaults are the model's nominal values. Change these once the real numbers are measured.
RANDOM_RANGES = {
    'friction': (0.6, 1.0),       # foot/floor sliding friction
    'kp': (12.0, 30.0),           # servo gain N m/rad
    'zero_sd_deg': 1.5,           # per-joint zero error (calibration residual), deg, normal sd
    'deadband_deg': (0.0, 1.0),   # servo deadband: no correction for errors smaller than this
    'backlash_deg': (0.0, 1.0),   # gear play (total): the horn moves freely this much around the servo
                                  # target. Sean, Dec 18: pushing a toe fore/aft moves it ~10 mm (~3.6 deg
                                  # of coxa at ~160 mm reach) before the robot slides. 2-4 deg everywhere shortens walks by 35-70 mm,
                                  # which the Dec 18 video does not show, so the default range stays small
}


class HexSim:
    def __init__(self, gait='ripple', model_path=MODEL_PATH, friction=None, kp=None, seed=0,
                 walls=None, heights=None, randomize=None, slope_deg=0.0, slope_dir_deg=0.0, backlash_deg=None,
                 aniso=None):
        """randomize: a numpy Generator -> draw friction, kp, zero errors and deadband from
        RANDOM_RANGES (explicit friction / kp still win). self.params holds what was used."""
        self.model = build_model(model_path, walls, heights=heights, aniso=aniso)
        m = self.model
        r = randomize
        self.params = {
            'friction': friction if friction is not None else (r.uniform(*RANDOM_RANGES['friction']) if r is not None else None),
            'kp': kp if kp is not None else (r.uniform(*RANDOM_RANGES['kp']) if r is not None else None),
            'zero_deg': (r.normal(0, RANDOM_RANGES['zero_sd_deg'], 18) if r is not None else np.zeros(18)),
            'deadband_deg': (r.uniform(*RANDOM_RANGES['deadband_deg']) if r is not None else 0.0),
            'backlash_deg': backlash_deg if backlash_deg is not None else
                            (r.uniform(*RANDOM_RANGES['backlash_deg']) if r is not None else 0.0),
        }
        friction, kp = self.params['friction'], self.params['kp']
        if friction is not None:                      # sliding friction of feet and floor
            for g in range(m.ngeom):
                if m.geom_contype[g] or m.geom_conaffinity[g]:
                    m.geom_friction[g, 0] = friction
        if kp is not None:                            # servo stiffness (position actuator gain)
            m.actuator_gainprm[:, 0] = kp
            m.actuator_biasprm[:, 1] = -kp
        if slope_deg:                                 # tilted floor = tilted gravity; downhill toward slope_dir_deg
            g, th, ph = 9.81, math.radians(slope_deg), math.radians(slope_dir_deg)
            m.opt.gravity[:] = [g * math.sin(th) * math.cos(ph), g * math.sin(th) * math.sin(ph), -g * math.cos(th)]
        self.params['slope_deg'], self.params['slope_dir_deg'] = slope_deg, slope_dir_deg
        self.data = mujoco.MjData(m)
        self.rng = np.random.default_rng(seed)
        self.n_sub = int(round(DT / m.opt.timestep))
        self.foot_geoms = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, f'{n}_foot') for n in LEGS]
        self.floor = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, 'floor')
        self.root_qadr = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, 'root')]
        self.servo = np.radians(HOME_DEG)             # where each servo is holding (deadband model)
        self.reset(gait)

    def reset(self, gait='ripple'):
        m, d = self.model, self.data
        mujoco.mj_resetDataKeyframe(m, d, mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_KEY, 'stand'))
        for _ in range(500):                          # settle on the floor for 0.5 s
            mujoco.mj_step(m, d)
        self.gait = gait
        T = GAIT_CFG[gait][0]
        # Same order as the real robot: the ESP32 boots in tripod, then walk_test.get_ready() presses N
        # and the firmware calls walker.set_gait(), which also moves the phase to "R1 starts its swing".
        self.walker = Walker('tripod', T, SWING_H)
        self.walker.set_gait(gait, T)
        self.shaper = CommandShaper(gait)
        self.prev = HOME_DEG.copy()
        self.odo = np.zeros(3)                        # x mm, y mm, yaw deg (firmware odo_x/odo_y/odo_yaw)
        self.t = 0.0
        self.ik_fail = 0
        self.clamps = 0

    def place(self, x_mm, y_mm, yaw_deg):
        """Put the standing robot at a world pose (mm, deg) and let it settle for 0.3 s."""
        q, a = self.data.qpos, self.root_qadr
        z = q[a + 2]
        q[a:a + 3] = [x_mm / 1000, y_mm / 1000, z]
        h = math.radians(yaw_deg) / 2
        q[a + 3:a + 7] = [math.cos(h), 0, 0, math.sin(h)]
        self.data.qvel[:] = 0
        mujoco.mj_forward(self.model, self.data)
        for _ in range(300):
            mujoco.mj_step(self.model, self.data)

    # ---- what the robot "knows" vs what really happened -------------------------------
    def true_pose(self):
        """Body pose in the world: x, y in mm, yaw in deg."""
        q = self.data.qpos
        return np.array([q[0] * 1000, q[1] * 1000, yaw_of(q[3:7])])

    def contacts(self):
        """6 bools: is foot i touching the floor."""
        on = np.zeros(6, dtype=bool)
        for c in self.data.contact[:self.data.ncon]:
            for i, g in enumerate(self.foot_geoms):
                if (c.geom1 == g and c.geom2 == self.floor) or (c.geom2 == g and c.geom1 == self.floor):
                    on[i] = True
        return on

    def imu(self):
        d = self.data
        return {'quat': d.sensor('imu_quat').data.copy(),
                'gyro': d.sensor('imu_gyro').data.copy(),
                'acc': d.sensor('imu_acc').data.copy()}

    @property
    def stopped(self):
        return self.walker.stopped

    # ---- one 20 ms frame, same order as hexapod.ino ---------------------------------
    def frame(self, lx=0.0, ly=0.0, rx=0.0, override=None):
        """override = (leg index, (x, y, z) mm body frame): that foot goes there instead (wall probes)."""
        cmd = self.shaper.shape(lx, ly, rx)
        was_stopped = self.walker.stopped
        feet = self.walker.step(cmd[0], cmd[1], cmd[2], DT)
        if override is not None:
            feet[override[0]] = override[1]

        th, status = body_ik(np.zeros(6), feet)
        th = th.flatten()
        bad = np.isnan(th)
        if bad.any():                                 # no IK solution: keep that joint where it was
            self.ik_fail += 1
            th[bad] = self.prev[bad]
        lo, hi = self.prev - MAX_STEP, self.prev + MAX_STEP
        self.clamps += int(np.sum((th < lo) | (th > hi)))
        th = np.clip(th, lo, hi)
        self.prev = th

        if not (was_stopped and self.walker.stopped):  # commanded odometry (hexapod.ino)
            yaw = math.radians(self.odo[2])
            self.odo[0] += (cmd[0] * math.cos(yaw) - cmd[1] * math.sin(yaw)) * DT
            self.odo[1] += (cmd[0] * math.sin(yaw) + cmd[1] * math.cos(yaw)) * DT
            self.odo[2] += cmd[2] * DT

        # servo: the joint really goes to the commanded angle + its zero error; inside the deadband
        # the servo does not correct (keeps its last target)
        tgt = np.radians(th + self.params['zero_deg'])
        db = math.radians(self.params['deadband_deg'])
        if db > 0:
            q = self.data.qpos[7:25]
            move = np.abs(tgt - q) > db
            self.servo = np.where(move, tgt, self.servo)
            tgt = self.servo
        vmax = self.params.get('servo_vmax')          # servo slew limit under load, deg/s (None = ideal)
        if vmax:
            step = math.radians(vmax) * DT
            self.slew = getattr(self, 'slew', None)
            if self.slew is None:
                self.slew = tgt.copy()
            self.slew = self.slew + np.clip(tgt - self.slew, -step, step)
            tgt = self.slew
        bl = np.radians(np.tile(np.atleast_1d(self.params['backlash_deg']), 18)[:18]
                        if np.size(self.params['backlash_deg']) in (1, 3) else self.params['backlash_deg']) / 2
        if np.any(bl > 0):                                    # gear play: no torque while the joint is inside the gap
            for _ in range(self.n_sub):
                self.data.ctrl[:] = np.clip(self.data.qpos[7:25], tgt - bl, tgt + bl)
                mujoco.mj_step(self.model, self.data)
        else:
            self.data.ctrl[:] = tgt
            for _ in range(self.n_sub):
                mujoco.mj_step(self.model, self.data)
        self.t += DT
        return cmd
