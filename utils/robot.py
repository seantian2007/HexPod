"""Motion primitives for the wall-following experiments (stage 8, X6 onward), run on the computer.

The ESP32 still does the walking; this class only decides which sticks / probes to send,
using the per-frame data the robot streams back (imu_yaw, commanded odometry).

    bot = Robot(link)          # 20 Hz stick sender + per-frame data log (logs/<date>_<time>.csv)
    bot.ready()                # stand up / unpark, tripod, odometry and IMU heading zeroed
    bot.turn(30)               # turn 30 deg CCW (left), closed loop on the gyro heading
    bot.walk(200)              # walk 200 mm forward, heading held by the gyro
    r = bot.probe('L')         # r['contact'], r['ext'] (mm the toe moved), r['gap'] (wall distance, mm)
    a = bot.wall_angle()       # a['deg']: nose turned AWAY from the left wall (+), standing still
    h = bot.wall_height()      # h['cls']: wall top between h['lo'] and h['hi'] mm above the floor
    bot.close()

Calibration constants (from the X1-X5 report, 2026-11-25) live at the top of this file.
"""
import math
import queue
import threading
import time

from walk_test import get_ready

RATE = 20                  # Hz stick updates (the ESP32 stops after 300 ms without one)
V_MAX = 0.38 * 150         # mm/s, tripod at a full stick (command.cpp)
W_MAX = min(0.15 * 150, 21.0)   # deg/s, tripod at a full stick
ODO_SCALE = 0.85           # X3: real distance / commanded distance (indoor floor, hot-glue toes)
# X8 runs 1-2: sideways walking is lopsided, the rightward slip helps one way and fights the other.
# real / commanded: LEFT 0.35-0.45 (3 strafes), RIGHT >= 1.1 (2 strafes, both overshot out of reach).
STRAFE_SCALE_L = 0.4
STRAFE_SCALE_R = 1.1
PROBE_OFFSET = 20.0        # X5: ext = PROBE_SLOPE * gap + PROBE_OFFSET (mm), recalibrate in X5c
PROBE_SLOPE = 0.89
PROBE_DX = 60.0           # firmware PROBE_DX: probes A / P touch the wall 2*PROBE_DX apart along x
ANGLE_ZERO = -0.5         # X6: wall_angle() reading with the robot truly parallel (deg), subtract it
HEIGHTS = (15, 30, 45, 60, 80, 100, 120)  # X7: real toe heights above the floor tried by wall_height(), low to high
# X7: a lifted leg sags, less the higher it goes. Real toe height -> commanded lift, from the lift
# that just cleared a wall: 20 mm wall hit at 40, cleared at 45; 55 mm wall hit at 60, cleared at 65;
# X7b (body shifted): 100 mm wall hit at 100, cleared at 110.
HEIGHT_CAL = ((20.0, 42.5), (55.0, 62.5), (100.0, 105.0))


def lift_for(h):
    """Commanded lift (mm) that puts the toe h mm above the floor: piecewise linear through
    HEIGHT_CAL, the end segments carried on outside it."""
    pts = HEIGHT_CAL
    k = 1
    while k < len(pts) - 1 and h > pts[k][0]:
        k += 1
    (h0, c0), (h1, c1) = pts[k - 1], pts[k]
    return c0 + (h - h0) * (c1 - c0) / (h1 - h0)
DRIFT_DEG = 15.0          # X6: walking forward slips this many deg to the RIGHT; walk() steers left by it


# X7b: probe reach, a copy of the firmware tables (hexapod.ino). Lifts above 60 mm slide the
# body 30 mm right first; then the toe must stay between ext_min and ext_max at that lift.
_EMIN_Z, _EMIN_E = (0, 50, 60), (0, 0, 10)
_SZ = (0, 20, 40, 60, 70, 80, 90, 100, 110, 120, 130, 140, 150)
_SEMIN = (0, 0, 0, 0, 0, 0, 5, 11, 16, 20, 23, 25, 27)
_SEMAX = (50, 59, 65, 69, 70, 71, 71, 71, 70, 69, 67, 65, 62)
LIFT_MAX = 150
REACH_MARGIN = 8          # mm: the toe must start this far short of where it meets the wall
EXT_CREEP = 5             # X7: contact ext grows ~3-5 mm per higher probe level (same wall)


def _interp(zs, es, z):
    if z <= zs[0]:
        return es[0]
    for k in range(1, len(zs)):
        if z <= zs[k]:
            return es[k - 1] + (z - zs[k - 1]) / (zs[k] - zs[k - 1]) * (es[k] - es[k - 1])
    return es[-1]


def probe_reach(lift):
    """(ext_min, ext_max) in mm for a side-L probe at this commanded lift."""
    if lift > 60:
        return _interp(_SZ, _SEMIN, lift), _interp(_SZ, _SEMAX, lift)
    return _interp(_EMIN_Z, _EMIN_E, lift), 95.0


def can_probe(lift, gap):
    """True if a side-L probe at this lift can feel a wall `gap` mm away: the toe goes up
    short of the wall and can still reach it with room to spare."""
    if lift > LIFT_MAX:
        return False
    contact = PROBE_SLOPE * gap + PROBE_OFFSET
    e_min, e_max = probe_reach(lift)
    return e_min + REACH_MARGIN <= contact and contact + 10 <= e_max


def can_reach(lift, last_ext):
    """Same check from the contact ext of the previous (lower) probe on this wall, plus the
    creep. X7b round 3: wall ~50 mm away, ext 68 at lift 80, then 90+ could not reach it (max 71)
    and looked like 'wall top passed'. A miss there would be a false answer, so do not try."""
    if lift > LIFT_MAX:
        return False
    e_min, e_max = probe_reach(lift)
    expect = last_ext + EXT_CREEP
    return e_min + REACH_MARGIN <= last_ext and expect + 1 <= e_max   # e_max already has 5 mm IK margin


FAST_V = 40.0             # X8: mm/s for the far part of a probe (firmware allows up to 40)


def ext_for(gap):
    """Side-probe ext (mm) expected for a wall gap (X5 line)."""
    return PROBE_SLOPE * gap + PROBE_OFFSET


def clip(v, lo, hi):
    return max(lo, min(hi, v))


class Robot:
    def __init__(self, link, record=True):
        self.link = link
        self.sticks = (0.0, 0.0, 0.0)          # lx, ly, rx as esp_teleop sends them
        self._seq = 0
        self._stop = threading.Event()
        threading.Thread(target=self._sender, daemon=True).start()
        # the robot streams frames only while recording, and the primitives need them
        self.log_path = link.start_recording() if record else None

    # ---------- plumbing ----------
    def _sender(self):
        t0 = time.perf_counter()
        while not self._stop.is_set():
            self._seq += 1
            lx, ly, rx = self.sticks
            self.link.send(f'C,{self._seq},{lx:.3f},{ly:.3f},{rx:.3f}')
            while time.perf_counter() < t0 + self._seq / RATE:
                time.sleep(0.002)

    def _frame(self, timeout=1.0):
        """Latest frame, waiting up to timeout for a fresh one (< 0.2 s old)."""
        end = time.time() + timeout
        while time.time() < end:
            f = self.link.frame
            if f is not None and time.time() - self.link.frame_time < 0.2:
                return f
            time.sleep(0.01)
        raise TimeoutError('no per-frame data from the robot (WiFi? recording on?)')

    def _drain(self):
        """Forget old log lines, so wait_for() only sees what comes after this."""
        while True:
            try:
                self.link.lines.get_nowait()
            except queue.Empty:
                return

    def _wait_stopped(self, timeout=10):
        try:
            self.link.wait_for('stopped: odo', timeout)
        except TimeoutError:
            pass                               # already stopped (nothing moved): fine

    def yaw(self):
        y = self._frame()['imu_yaw']
        if math.isnan(y):
            raise RuntimeError('IMU heading not ready: let the robot stand still for 2 s')
        return y

    # ---------- primitives ----------
    def ready(self):
        get_ready(self.link, 'tripod')
        end = time.time() + 6                  # the gyro bias needs ~1.5 s of standing still
        while time.time() < end:
            if not math.isnan(self._frame()['imu_yaw']):
                return
            time.sleep(0.1)
        raise RuntimeError('IMU heading still not ready after 6 s')

    def turn(self, deg, tol=2.0, _retry=True):
        """Turn deg (CCW +) in place, stopping on the gyro heading. Returns the turn measured by the gyro."""
        start = self.yaw()
        target = start + deg
        self._drain()
        end = time.time() + abs(deg) / W_MAX * 2 + 10
        while time.time() < end:
            err = target - self.yaw()
            if abs(err) < tol:
                break
            k = clip(abs(err) / 20.0, 0.25, 1.0)   # slow down over the last 20 deg
            self.sticks = (0.0, 0.0, -math.copysign(k, err))   # stick right = clockwise
            time.sleep(1 / RATE)
        self.sticks = (0.0, 0.0, 0.0)
        self._wait_stopped()
        err = target - self.yaw()
        if _retry and abs(err) > 3.0:             # the settle step overshot: one small correction
            self.turn(err, tol, _retry=False)
        return self.yaw() - start

    def walk(self, dist, hold_heading=True):
        """Walk dist mm forward (real distance, ODO_SCALE applied). Returns the real distance estimate."""
        f = self._frame()
        x0, y0, yaw0 = f['odo_x'], f['odo_y'], self.yaw()
        need = abs(dist) / ODO_SCALE                # commanded mm
        self._drain()
        end = time.time() + need / V_MAX * 2 + 10
        while time.time() < end:
            f = self._frame()
            done = math.hypot(f['odo_x'] - x0, f['odo_y'] - y0)
            if done >= need:
                break
            ly = math.copysign(clip((need - done) / 40.0, 0.3, 1.0), dist)
            lx = -ly * math.tan(math.radians(DRIFT_DEG))   # stick left (lx < 0) against the slip
            rx = 0.0
            if hold_heading and not math.isnan(f['imu_yaw']):
                rx = -clip((yaw0 - f['imu_yaw']) / 10.0, -0.3, 0.3)   # small turn back to yaw0
            self.sticks = (lx, ly, rx)
            time.sleep(1 / RATE)
        self.sticks = (0.0, 0.0, 0.0)
        self._wait_stopped()
        f = self._frame()
        return math.hypot(f['odo_x'] - x0, f['odo_y'] - y0) * ODO_SCALE

    def strafe(self, dist, hold_heading=True):
        """Walk dist mm sideways, + = LEFT (toward the wall), on the commanded odometry with
        STRAFE_SCALE_L / _R (rough: check with a probe afterwards). Returns the estimate."""
        f = self._frame()
        x0, y0, yaw0 = f['odo_x'], f['odo_y'], self.yaw()
        scale = STRAFE_SCALE_L if dist > 0 else STRAFE_SCALE_R
        need = abs(dist) / scale
        self._drain()
        end = time.time() + need / V_MAX * 2 + 10
        while time.time() < end:
            f = self._frame()
            done = math.hypot(f['odo_x'] - x0, f['odo_y'] - y0)
            if done >= need:
                break
            lx = -math.copysign(clip((need - done) / 40.0, 0.3, 1.0), dist)   # stick left (lx < 0) = left
            rx = 0.0
            if hold_heading and not math.isnan(f['imu_yaw']):
                rx = -clip((yaw0 - f['imu_yaw']) / 10.0, -0.3, 0.3)
            self.sticks = (lx, 0.0, rx)
            time.sleep(1 / RATE)
        self.sticks = (0.0, 0.0, 0.0)
        self._wait_stopped()
        f = self._frame()
        return math.copysign(math.hypot(f['odo_x'] - x0, f['odo_y'] - y0) * scale, dist)

    def probe(self, side='L', thresh_ma=150, max_mm=95, lift_mm=50, v_fast=20, slow_from=0):
        """One wall probe. v_fast / slow_from (X8): go out at v_fast mm/s until ext = slow_from, then 20. Returns dict(contact, ext, gap); gap = wall distance in mm, None if no wall."""
        self._drain()
        self.link.probe(side, thresh_ma, max_mm, lift_mm, v_fast, slow_from)
        line = self.link.wait_for('probe ', 3)   # "probe L: start" or "probe refused: ..."
        if 'refused' in line:
            raise RuntimeError(line)
        line = self.link.wait_for('probe side=', 30)   # high probes slide the body: ~15 s
        r = dict(kv.split('=') for kv in line.split()[1:] if '=' in kv)
        contact = r['contact'] == '1'
        ext = float(r['ext'])
        gap = (ext - PROBE_OFFSET) / PROBE_SLOPE if contact else None
        return dict(contact=contact, ext=ext, gap=gap, base=float(r['base']), peak=float(r['peak']), by=r['by'])

    def wall_angle(self, gap_guess=None):
        """Angle to the left wall without walking: L2 probes PROBE_DX forward (A) and backward (P).
        Returns dict(deg, gap_a, gap_p) with deg > 0 = nose turned away from the wall
        (the front probe is farther), or None if either probe found no wall.
        gap_guess (X8): rough wall gap -> both probes go out fast until 20 mm short of it."""
        fast = {}
        if gap_guess is not None:
            fast = dict(v_fast=FAST_V, slow_from=ext_for(gap_guess) - 20)
        a = self.probe('A', **fast)
        if a['contact'] and gap_guess is not None:
            fast = dict(v_fast=FAST_V, slow_from=ext_for(a['gap']) - 20)
        p = self.probe('P', **fast)
        if not (a['contact'] and p['contact']):
            return None
        deg = math.degrees(math.atan2(a['gap'] - p['gap'], 2 * PROBE_DX)) - ANGLE_ZERO
        return dict(deg=deg, gap_a=a['gap'], gap_p=p['gap'])

    def wall_height(self, heights=HEIGHTS):
        """Wall height class with side probes at rising real toe heights (mm above the floor;
        the commanded lift is lift_for(h)).
        Stops at the first height that finds no wall. Returns dict(lo, hi, hits, limit):
        the wall top is between lo and hi (lo = 0: not even the lowest probe touched;
        hi = None: taller than the highest probe), hits = [(height, contact, ext), ...].
        X7b: a higher height the toe cannot reach from the last contact ext (can_reach) is not
        tried, and limit = that height (None if every height was tried)."""
        hits, lo, last = [], 0, None
        for h in heights:
            lift = lift_for(h)
            if last is not None and not can_reach(lift, last):
                return dict(lo=lo, hi=None, hits=hits, limit=h)
            r = self.probe('L', lift_mm=lift)
            hits.append((h, r['contact'], r['ext']))
            if not r['contact']:
                return dict(lo=lo, hi=h, hits=hits, limit=None)
            last = r['ext']
            lo = h
        return dict(lo=lo, hi=None, hits=hits, limit=None)

    def close(self):
        self.sticks = (0.0, 0.0, 0.0)
        try:
            if self.link.recording:
                self.link.stop_recording()
            self.link.event('B')
            time.sleep(0.5)
        finally:
            self._stop.set()
            self.link.close()
