"""The robot link, with MuJoCo physics behind it: drop-in for the WiFi link in Robot / exp_follow.

What comes from where:
  * body motion  : MuJoCo (sim/hexsim.py), driven frame by frame by the same shaper, Walker and IK
                   as the ESP32. Nothing hand-tuned: no scale, slip or turn-shift model.
  * odometry     : the firmware's commanded odometry (HexSim.odo), exactly as on the robot
  * IMU          : yaw = true yaw + a constant gyro drift + noise; ax/ay = MuJoCo accelerometer
  * probes       : still the ray casts of the kinematic sim (sim/kin_link.py), measured from the
                   TRUE MuJoCo pose. The probing leg itself is not simulated yet.
  * time         : a virtual clock (sim/vclock.py) ticked by the physics thread.
"""
import math
import os
import queue
import threading

import numpy as np

from . import kin_link
from .hexsim import HexSim, DT

IMU_BIAS = (0.02, 0.51)            # m/s^2, like the real board (kin_link BX, BY)
PHYS_PROBE = os.environ.get('SIM_PHYS_PROBE', '0') not in ('0', '')
PROBE_FN = float(os.environ.get('SIM_PROBE_FN', '3.0'))     # N: toe-wall contact force taken as "contact"
                                                             # (the real one is a 150 mA current rise)


class ProbeMotion:
    """The probing toe's path, frame by frame, like hexapod.ino's probe state machine: lift (with the
    A/P/G/S pre-shift), go out until the leg's joint torque rises PROBE_TAU above its free-air level for
    2 frames (or max_mm), come back, lower. Feet in the standing body frame (mm), legs R1 R2 R3 L1 L2 L3."""
    DEFAULT = {0: (225.48, -130.19, -89.5), 4: (0.0, 260.38, -89.5), 3: (225.48, 130.19, -89.5), 5: (-225.48, 130.19, -89.5),
               2: (-225.48, -130.19, -89.5)}

    def __init__(self, side, max_mm, lift_mm, reach=None):
        leg = {'L': 4, 'A': 4, 'P': 4, 'S': 4, 'F': 3, 'G': 3, 'H': 0, 'R': 5, 'B': 2}[side]
        x0, y0, z0 = self.DEFAULT[leg]
        self.leg, self.p0 = leg, np.array([x0, y0, z0])
        pre = {'A': (60, 0), 'P': (-60, 0), 'S': (20, 0)}.get(side, (0, 0))
        top = self.p0 + np.array([pre[0], pre[1], min(lift_mm, 60.0)])
        if side in ('L', 'A', 'P'):
            out = [(np.array([0, 1.0, 0]), max_mm)]
        elif side in ('F', 'H'):
            out = [(np.array([1.0, 0, 0]), max_mm)]
        elif side == 'G':
            f = min(max_mm, reach or 75.0)
            out = [(np.array([1.0, 0, 0]), f), (np.array([0, 1.0, 0]), max(0.0, max_mm - f))]
        elif side == 'S':
            r = reach or 40.0
            out = [(np.array([0, 1.0, 0]), r), (np.array([-1.0, 0, 0]), min(130.0, max_mm))]
        else:                       # R, B: backward
            out = [(np.array([-1.0, 0, 0]), max_mm)]
        self.path = [('lift', self.p0, top, 50.0)]
        p = top
        for d, L in out:
            q = p + d * L
            self.path.append(('out', p, q, 20.0))
            p = q
        self.top = top
        self.state, self.k, self.pos = 0, 0, self.p0.copy()
        self.base, self.hits, self.contact = [], 0, False

    def _wall_force(self, sim):
        """Normal force (N) between the probing foot and anything that is not the floor."""
        import mujoco
        g = sim.foot_geoms[self.leg]; f = 0.0; out = np.zeros(6)
        for j, c in enumerate(sim.data.contact[:sim.data.ncon]):
            if (c.geom1 == g and c.geom2 != sim.floor) or (c.geom2 == g and c.geom1 != sim.floor):
                mujoco.mj_contactForce(sim.model, sim.data, j, out); f += abs(out[0])
        return f

    def next(self, sim):
        """Foot target for this frame, or None when done."""
        if self.state < len(self.path):
            kind, a, b, v = self.path[self.state]
            L = float(np.linalg.norm(b - a))
            step = v * DT
            if kind == 'out':
                if True:
                    self.hits = self.hits + 1 if self._wall_force(sim) > PROBE_FN else 0
                    if self.hits >= 2:
                        self.contact = True
                        self.contact_target = self.pos.copy()
                        self.contact_segment = self.state
                        self.contact_extent = float(np.linalg.norm(self.pos - a))
                        self.back = [self.pos.copy()]
                        self.state = len(self.path)
                        return self.pos
            d = b - self.pos
            n = float(np.linalg.norm(d))
            if n <= step or L == 0:
                self.pos = b.copy(); self.state += 1
            else:
                self.pos = self.pos + d / n * step
            return self.pos
        # back the same way at 70 mm/s, then lower at 50 mm/s
        if not hasattr(self, 'ret'):
            pts = [self.top] if not np.allclose(self.pos, self.top) else []
            self.ret = pts + [self.p0]
        if not self.ret:
            return None
        tgt = self.ret[0]
        v = 50.0 if len(self.ret) == 1 else 70.0
        d = tgt - self.pos; n = float(np.linalg.norm(d))
        if n <= v * DT:
            self.pos = tgt.copy(); self.ret.pop(0)
        else:
            self.pos = self.pos + d / n * v * DT
        return self.pos


class MjLink(kin_link.SimLink):
    def __init__(self, clock, walls, heights=None, seed=1, gait='ripple', randomize=True,
                 gyro_drift_dpm=None, bias=None, **sim_kw):
        # not SimLink.__init__: that starts the kinematic integrator
        self.clock = clock
        self.w = kin_link.World(seed=seed, walls=walls, heights=heights)   # probe geometry + rng
        rng = np.random.default_rng(seed) if randomize else None
        if bias is not None:        # the fitted bias model of this robot (sim/fit_bias.py), no randomization
            from .fit_bias import make_sim
            self.sim = make_sim(gait, bias, walls=walls, heights=heights, place_tripod=False)
        else:
            self.sim = HexSim(gait, walls=walls, heights=heights, randomize=rng, **sim_kw)
        self.gyro_drift = gyro_drift_dpm if gyro_drift_dpm is not None else (
            float(rng.uniform(-1.2, 1.2)) if rng is not None else 0.0)        # deg/min, real 0.7-1.2
        self.sim.params['gyro_drift_dpm'] = self.gyro_drift
        self.rng = rng or np.random.default_rng(seed)
        self.mixed_floor = os.environ.get('SIM_FLOOR_STRIPES') == '1'
        self.active_bias = os.environ.get('SIM_ACTIVE_GYRO') == '1'
        if self.mixed_floor:
            model = self.sim.model
            pairs = []
            for foot in self.sim.foot_geoms:
                match = [i for i,(a,b) in enumerate(zip(model.pair_geom1,model.pair_geom2))
                         if {a,b} == {self.sim.floor,foot}]
                if len(match) != 1:
                    raise ValueError('striped floor requires explicit foot-floor contact pairs')
                pairs.append(match[0])
            self.floor_pairs = np.array(pairs)
        self.lines = queue.Queue()
        self.on_line = lambda t: None
        self.frame, self.frame_time = None, 0.0
        self.sticks = (0.0, 0.0, 0.0)
        self.ox = self.oy = self.oyaw = 0.0
        self.probe_phase = 0
        self.last_c = -1e9
        self.recording = False
        self.min_clear = self.min_turn_clear = 1e9
        self.turn_shift = None
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._yaw0 = 0.0                  # imu_yaw = true yaw - _yaw0 + drift (like the real IMU)
        self._place = None
        self.turn_start = 0.0
        threading.Thread(target=self._loop, daemon=True).start()

    # ---- true pose: read from MuJoCo; setting it places the robot (run scripts do link.X = ...) ----
    def _truth(self):
        return self.sim.true_pose()

    @property
    def X(self):
        return self._truth()[0]

    @property
    def Y(self):
        return self._truth()[1]

    @property
    def yaw(self):
        return self._truth()[2]

    def place(self, X, Y, yaw):
        with self._lock:
            self.sim.place(X, Y, yaw)
            self._yaw0 = 0.0              # the real IMU starts at the true heading in the run scripts

    @X.setter
    def X(self, v):
        p = self._truth()
        self.place(v, p[1], p[2])

    @Y.setter
    def Y(self, v):
        p = self._truth()
        self.place(p[0], v, p[2])

    @yaw.setter
    def yaw(self, v):
        p = self._truth()
        self.place(p[0], p[1], v)

    def event(self, x):
        if x == 'Z':
            with self._lock:
                self.sim.odo[:] = 0.0

    def _loop(self):
        cols = ['frame', 't_ms', 'vx', 'vy', 'w', 'odo_x', 'odo_y', 'odo_yaw', 'ax', 'ay', 'az', 'imu_yaw',
                'probe', 'probe_ext']
        k, was_stopped = 0, True
        unwrap, last_yaw = 0.0, None
        active_seconds = 0.0
        while not self._stop.is_set():
            k += 1
            if self.clock.t - self.last_c > 0.5:                 # the ESP32 stops when the sticks stop coming
                self.sticks = (0.0, 0.0, 0.0)
            lx, ly, rx = self.sticks
            with self._lock:
                if self.mixed_floor:
                    # Per-foot friction on alternating 0.6 m strips in world x.
                    foot_x = self.sim.data.geom_xpos[self.sim.foot_geoms, 0]
                    mu = np.where(np.floor(foot_x / 0.6).astype(int) % 2, 0.20, 0.80)
                    self.sim.model.pair_friction[self.floor_pairs, :2] = mu[:, None]
                pm = getattr(self, 'pm', None)
                if pm is not None:
                    tgt = pm.next(self.sim)
                    if tgt is None:
                        self.pm = None
                        cmd = self.sim.frame(0.0, 0.0, 0.0)
                    else:
                        cmd = self.sim.frame(0.0, 0.0, 0.0, override=(pm.leg, tgt))
                elif self.probe_phase:
                    cmd = self.sim.frame(0.0, 0.0, 0.0)
                else:
                    cmd = self.sim.frame(lx, ly, rx)
                stopped = self.sim.stopped
                X, Y, yaw = self.sim.true_pose()
                acc = self.sim.data.sensor('imu_acc').data
                ox, oy, oyaw = self.sim.odo
            if last_yaw is not None:                             # continuous yaw like the real IMU
                unwrap += (yaw - last_yaw + 180) % 360 - 180
            else:
                unwrap = yaw
            last_yaw = yaw
            self.ox, self.oy, self.oyaw = ox, oy, oyaw
            if not stopped or pm is not None:
                active_seconds += DT
            drift_time = active_seconds if self.active_bias else self.clock.t
            imu_yaw = unwrap + self.gyro_drift * drift_time / 60.0 + self.rng.normal(0, 0.05)
            ax = acc[0] + IMU_BIAS[0] + self.rng.normal(0, 0.03)
            ay = acc[1] + IMU_BIAS[1] + self.rng.normal(0, 0.03)
            if k % 5 == 0:
                cl = self.clearance()
                self.min_clear = min(self.min_clear, cl)
                tc = self.toe_clearance()
                if tc[0] < getattr(self, 'min_toe', (1e9, None))[0]:
                    self.min_toe = tc
            if stopped and not was_stopped:
                self._log(f'stopped: odo x={ox:.1f} mm y={oy:.1f} mm yaw={oyaw:.1f} deg')
            was_stopped = stopped
            vals = [k, k * 20, cmd[0], cmd[1], cmd[2], ox, oy, oyaw, ax, ay, acc[2], imu_yaw, self.probe_phase, 0]
            self.frame = dict(zip(cols, map(float, vals)))
            self.frame_time = self.clock.time()
            if self.recording and getattr(self, '_csv', None):
                if not self._csv_hdr:
                    self._csv.write(','.join(cols) + '\n')
                    self._csv_hdr = True
                self._csv.write(','.join(f'{v:.3f}' for v in vals) + '\n')
                if getattr(self, '_tcsv', None):
                    self._tcsv.write(f'{k},{X:.2f},{Y:.2f},{yaw:.3f}\n')
            self.clock.tick(DT)

    def _probe(self, side, max_mm, reach, lift_mm=50):
        """SIM_PHYS_PROBE=1: the reported ext still comes from the ray cast at the start pose (so the
        probe lines are unchanged), but the leg really moves out in MuJoCo, touches the wall, comes back."""
        if not PHYS_PROBE:
            return super()._probe(side, max_mm, reach, lift_mm)
        got = []
        orig = self._log
        self._log = lambda t: got.append(t) if t.startswith('probe side=') else orig(t)
        try:
            super()._probe(side, max_mm, reach, lift_mm)
        finally:
            self._log = orig
        if self.sim.stopped is False:
            pass
        self.probe_phase = 2
        motion = ProbeMotion(side, max_mm, lift_mm, reach)
        self.pm = motion
        import time as _t
        while getattr(self, 'pm', None) is not None:
            _t.sleep(0.002)
        self.probe_phase = 0
        if os.environ.get('SIM_FORCE_READOUT') == '1':
            point = motion.contact_target if motion.contact else (math.nan,) * 3
            extension = motion.contact_extent if motion.contact else max_mm
            reason = 'current' if motion.contact else 'max_reach'
            if motion.contact and side == 'G' and motion.contact_segment == 2:
                extension += min(max_mm, reach or 75.0)
            if motion.contact and side == 'S' and motion.contact_segment == 1:
                extension, reason = 0.0, 'reach'
            x, y, z = point
            orig(f'probe side={side} contact={int(motion.contact)} ext={extension:.1f} '
                 f'x={x:.1f} y={y:.1f} z={z:.1f} base=600 peak=800 by={reason}')
        else:
            for t in got:
                orig(t)

    def send(self, line):
        f = line.split(',')
        if f[0] == 'C':
            self.sticks = (float(f[2]), float(f[3]), float(f[4]))
            self.last_c = self.clock.t
