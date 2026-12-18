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


class HexSim:
    def __init__(self, gait='ripple', model_path=MODEL_PATH, friction=None, kp=None, seed=0):
        self.model = mujoco.MjModel.from_xml_path(model_path)
        m = self.model
        if friction is not None:                      # sliding friction of feet and floor
            for g in range(m.ngeom):
                if m.geom_contype[g] or m.geom_conaffinity[g]:
                    m.geom_friction[g, 0] = friction
        if kp is not None:                            # servo stiffness (position actuator gain)
            m.actuator_gainprm[:, 0] = kp
            m.actuator_biasprm[:, 1] = -kp
        self.data = mujoco.MjData(m)
        self.rng = np.random.default_rng(seed)
        self.n_sub = int(round(DT / m.opt.timestep))
        self.foot_geoms = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, f'{n}_foot') for n in LEGS]
        self.floor = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, 'floor')
        self.reset(gait)

    def reset(self, gait='ripple'):
        m, d = self.model, self.data
        mujoco.mj_resetDataKeyframe(m, d, mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_KEY, 'stand'))
        for _ in range(500):                          # settle on the floor for 0.5 s
            mujoco.mj_step(m, d)
        self.gait = gait
        T = GAIT_CFG[gait][0]
        self.walker = Walker('tripod', T, SWING_H)
        self.walker.set_gait(gait, T)
        self.shaper = CommandShaper(gait)
        self.prev = HOME_DEG.copy()
        self.odo = np.zeros(3)                        # x mm, y mm, yaw deg (firmware odo_x/odo_y/odo_yaw)
        self.t = 0.0
        self.ik_fail = 0
        self.clamps = 0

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
    def frame(self, lx=0.0, ly=0.0, rx=0.0):
        cmd = self.shaper.shape(lx, ly, rx)
        was_stopped = self.walker.stopped
        feet = self.walker.step(cmd[0], cmd[1], cmd[2], DT)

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

        self.data.ctrl[:] = np.radians(th)
        for _ in range(self.n_sub):
            mujoco.mj_step(self.model, self.data)
        self.t += DT
        return cmd
