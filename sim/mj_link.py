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
        while not self._stop.is_set():
            k += 1
            if self.clock.t - self.last_c > 0.5:                 # the ESP32 stops when the sticks stop coming
                self.sticks = (0.0, 0.0, 0.0)
            lx, ly, rx = self.sticks
            with self._lock:
                if self.probe_phase:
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
            imu_yaw = unwrap + self.gyro_drift * self.clock.t / 60.0 + self.rng.normal(0, 0.05)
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

    def send(self, line):
        f = line.split(',')
        if f[0] == 'C':
            self.sticks = (float(f[2]), float(f[3]), float(f[4]))
            self.last_c = self.clock.t
