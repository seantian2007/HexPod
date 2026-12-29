"""Motion primitives for the wall-following experiments (stage 8, X6 onward), run on the computer.

The ESP32 still does the walking; this class only decides which sticks / probes to send,
using the per-frame data the robot streams back (imu_yaw, commanded odometry).

    bot = Robot(link)          # 20 Hz stick sender + per-frame data log (logs/<date>_<time>.csv)
    bot.ready()                # stand up / unpark, tripod, odometry and IMU heading zeroed
    bot.turn(30)               # turn 30 deg CCW (left), closed loop on the gyro heading
    bot.walk(200)              # walk 200 mm forward, heading held by the gyro, scale from the floor slope
    r = bot.probe('L')         # r['contact'], r['ext'] (mm the toe moved), r['gap'] (wall distance, mm)
    a = bot.wall_angle()       # a['deg']: nose turned AWAY from the left wall (+), standing still
    h = bot.wall_height()      # h['cls']: wall top between h['lo'] and h['hi'] mm above the floor
    bot.close()

Calibration constants (from the X1-X5 report, 2026-11-25) live at the top of this file.
"""
import collections
import math
import queue
import threading
import time

from walk_test import get_ready, GAITS

RATE = 20                  # Hz stick updates (the ESP32 stops after 300 ms without one)
V_MAX = 0.38 * 150         # mm/s, tripod at a full stick (command.cpp)
W_MAX = min(0.15 * 150, 21.0)   # deg/s, tripod at a full stick
from utils.contact_geometry import CONTACT_SIGMA, TOE_L2, reported_point

ODO_SCALE = 1.0  # Dec 15 no-prior (Sean): no calibration before a run; was 0.955
ODO_SCALE_X3 = 0.955       # real / commanded distance. x3_odo 2026-11-28, rubber toes: 10 x walk(50)
                           # 0.952, with the X8 probes in between 0.96 (was 0.85: X3, hot-glue toes)
                           # Since 2026-11-29 only the fallback / --odo fixed value: walk() uses odo_scale().
# 2026-11-29 (X8 logs, x9prep): the walk scale follows the floor SLOPE along the walking direction,
# read from the standing accelerometer. Ruler tests: open floor ~0.45 deg uphill -> 0.94-0.96,
# X8 wall B ~0.8 deg downhill -> 1.15-1.18. Fit: scale = SCALE_S0 + SCALE_K * downhill_deg.
# Out of sample (map wall lengths, 2 runs x walls B/C/D): rms error 16% (0.955) -> 11% (this).
ODO_MODE = 'fixed'         # Dec 15 no-prior: no slope model (exp1 fit) -> raw odometry, scale 1.0.
                           # 'slope' = odo_scale() from the floor slope, 'fixed' = ODO_SCALE always
SCALE_S0 = 1.03            # scale on a level floor
SCALE_K = 0.16             # scale per deg downhill (uphill = negative deg)
SCALE_RANGE = (0.90, 1.25) # never outside this (the fit covers -0.5 .. +0.9 deg)
# Standing accelerometer (m/s^2, body x forward, y left, z up) on a LEVEL floor: the IMU is not level
# in the body (uneven toes). Fitted from in-place corner turns in X8 runs 163441 / 220025:
# (0.038, 0.515) / (-0.001, 0.504) -> ~3 deg roll, right side low. Re-measure: python3 x3_odo.py tilt
TILT_B = (0.02, 0.51)
TILT_N = 100               # standing frames kept for the slope (2 s at 50 Hz), cleared when the heading changes
GRAVITY = 9.81
# x3_odo turn 2026-11-28: an in-place 90 deg turn also MOVES the body centre. mm per 90 deg, in the
# frame BEFORE the turn (x forward, y left). Right turn: 2 trials, (-30,-55) and (-45,-45).
TURN_SHIFT_R = (0.0, 0.0)  # Dec 15 no-prior (Sean): no calibration before a run; x3_odo value was (-37.5, -50.0)
TURN_SHIFT_L = (0.0, 0.0)         # left turn: 3 trials (20,50) (-25,-40) (-30,20): no consistent shift,
                                  # mean (-12,+10) is inside the scatter -> not compensated
TURN_COMP_MIN = 45.0              # only turns at least this big are compensated (corners, not heading trims)
# X8 runs 1-2: sideways walking is lopsided, the rightward slip helps one way and fights the other.
# real / commanded: LEFT 0.35-0.45. RIGHT: any short move ends up 20-45 mm (one gait cycle of
# slip), 1-4x what was asked (X8 runs 2-4) -> small commands, and x8 only moves right when too close.
# x3_odo 2026-11-28, rubber toes, 5 x strafe(30): LEFT 0.584/0.606/0.607, RIGHT 0.848/0.907/0.741
# (right measured with 15 mm commands; short right moves were nonlinear before, recheck if it overshoots)
STRAFE_SCALE_L = 1.0  # Dec 15 no-prior (Sean): no calibration before a run; was 0.77
STRAFE_SCALE_L_X8 = 0.77  # was 0.60 (Dec 13: lap 1 keep_gap strafes moved ~1.3x the estimate; back end 0.72-0.81)
STRAFE_SCALE_R = 1.0  # Dec 15 no-prior (Sean): no calibration before a run; was 0.92
STRAFE_SCALE_R_X8 = 0.92  # was 0.83 (Dec 13: back end estimate 0.86-0.97 on lap 1)
PROBE_OFFSET = 20.0        # X5: ext = PROBE_SLOPE * gap + PROBE_OFFSET (mm), recalibrate in X5c
PROBE_SLOPE = 1.0          # Dec 15 no-prior: the toe moves 1 mm per mm commanded (geometry); X5 fit was 0.89
PROBE_REPLY_S = 30.0      # wait this long for a probe's result line (high probes take ~15 s)
PROBE_RETRIES = 2         # X9 2026-11-29: a result line lost over WiFi -> probe again, up to this often
PROBE_DX = 60.0           # firmware PROBE_DX: probes A / P touch the wall 2*PROBE_DX apart along x
ANGLE_ZERO = 0.0          # Dec 15 no-prior; was 0.3 (measured)
ANGLE_ZERO_MEAS = 0.3          # wall_angle() reading with the robot truly parallel (deg), subtract it
                          # X6: -0.5; ap_cal 2026-11-28 (apcal_213728, 3 placements x 4): +0.3, std 1.5
ANGLE_ZERO_OLD = -0.5
AP_CHECK_DEG = 4.0        # wall_angle(): a bigger angle is measured again before anyone turns on it
AP_AGREE_DEG = 3.0        # two A/P readings closer than this agree (else a third, median)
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
DRIFT_DEG = 0.0           # Dec 15: 0 = no prior slip guess (no calibration before a run; the wall-follow EKF
                          # estimates the slip in-lap and steers with it). Was 12.0 from:
DRIFT_DEG_X6 = 12.0       # X6: walking forward slips this many deg to the RIGHT; walk() steers left by it.
                          # 15 -> 9 (2026-11-28, X8 run 155642: with 15 it drifted LEFT ~10 mm/100 mm = 5.7 deg).
                          # 9 -> 12 (2026-11-28, X8 run 211643 video): with 9 the motion was ~5 deg right of the
                          # body (x3_odo open floor 1-3 deg right). Interpolating 9 -> -4, 15 -> +5.7 gives 0 at ~11.5.
DRIFT_DEG_OLD = 9.0       # previous value, kept in case 12 overshoots (set DRIFT_DEG = DRIFT_DEG_OLD to go back).
                          # Start value only: Robot.drift_deg holds the live one (x8_follow adapts it).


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


IMU_READY_S = 20.0        # ready(): wait this long for the first imu_yaw (was 6)
SWEEP_X0 = 20.0           # X8 sweep (side S) starts this far forward of L2's standing spot (= firmware)
SWEEP_MAX = 130.0         # longest sweep: to x = -110
SWEEP_BIAS = 0.0          # Dec 15 no-prior; was 9.5 (X8 sweep calibration)
SWEEP_BIAS_X8 = 9.5          # X8 sweep calibration 2026-11-28 (4 rounds, true 0/20/55/70 mm): ext - 20 read
                          # +26/+9/+2/+10 mm too far (median 9.5): contact is felt a bit after the toe meets the end
FAST_V = 40.0             # X8: mm/s for the far part of a probe (firmware allows up to 40)


def ext_for(gap):
    """Side-probe ext (mm) expected for a wall gap (X5 line)."""
    return PROBE_SLOPE * gap + PROBE_OFFSET


class NoMotion(RuntimeError):
    """The robot does not move when told to (Dec 13 lap 2: a WiFi send error killed the stick-sending thread, and
    every walk after it did nothing for 20 minutes while the probes, sent from the main thread, still worked)."""


CMD_CHECK_S = 1.5      # s of non-zero sticks with the robot's echoed command still 0 -> restart the sender
CMD_DEAD_S = 30.0      # s of that, after the restart -> NoMotion (a longer WiFi outage ends the run)
NO_MOTION_N = 3        # consecutive walks / strafes / turns that moved ~nothing -> NoMotion


def clip(v, lo, hi):
    return max(lo, min(hi, v))


class Robot:
    def __init__(self, link, record=True, folder='logs', gait='ripple'):
        # gait (Dec 15): ripple by default (4 legs down at any time, ~0.4x the speed). x3_odo with tripod:
        # 6 x walk(50) went 370 mm but one walk(300) 300 mm (a start/stop surge per call); ripple: both 300.
        self.gait = gait
        fv, fw = GAITS[gait]
        self.v_max = fv * 150              # mm/s at a full stick (command.cpp GAIT_CFG)
        self.w_max = min(fw * 150, 21.0)   # deg/s at a full stick
        self.probe_model = 'legacy'
        self.drift_deg = DRIFT_DEG   # live slip compensation for walk() (deg, + = steer left)
        self.odo_mode = ODO_MODE     # 'slope' or 'fixed' (x3_odo / x8_follow --odo)
        self.last_scale = ODO_SCALE  # scale and floor slope the last walk() used (for the logs)
        self.last_slope = None
        self._tilt = collections.deque(maxlen=TILT_N)   # (ax, ay) of standing frames, same heading
        self._tilt_yaw = None        # imu_yaw when that buffer started
        self._tilt_t = 0.0           # frame_time of the last frame looked at
        self.link = link
        self.lost_replies = 0        # probe result lines that never arrived (probe() retried them)
        self.sticks = (0.0, 0.0, 0.0)          # lx, ly, rx as esp_teleop sends them
        self._seq = 0
        self._stop = threading.Event()
        self.sender_errors = 0       # sends that raised (WiFi): the sender keeps going (Dec 13)
        self.sender_restarts = 0
        self.no_motion_n = 0         # consecutive moves that went nowhere
        self._beat = time.time()     # last loop of the sender thread
        self.on_event = None         # callable(name, **kw) for the run log (exp_follow sets it)
        self._start_sender()
        # the robot streams frames only while recording, and the primitives need them
        # Dec 12 experiments: each run records into its own folder (utils/runlog.py)
        self.log_path = link.start_recording(folder) if record else None

    # ---------- plumbing ----------
    def _start_sender(self):
        self._sender_thread = threading.Thread(target=self._sender, daemon=True)
        self._sender_thread.start()

    def _sender(self):
        """Send the sticks at RATE Hz. A send that raises (a WiFi blip: OSError, or the SystemExit an older
        UdpLink.send turned it into) must not end this thread: on Dec 13 it did, silently, and the robot never
        moved again while the main thread kept probing."""
        t0 = time.perf_counter()
        n = 0
        while not self._stop.is_set():
            self._beat = time.time()
            n += 1
            self._seq += 1
            lx, ly, rx = self.sticks
            try:
                self.link.send(f'C,{self._seq},{lx:.3f},{ly:.3f},{rx:.3f}')
            except BaseException as e:                # noqa: B036 - the thread must survive anything
                self.sender_errors += 1
                if self.sender_errors <= 5 or self.sender_errors % 100 == 0:
                    print(f'  [link] stick send failed ({self.sender_errors}): {e!r}; going on')
                time.sleep(0.05)
                t0, n = time.perf_counter(), 0
                continue
            while time.perf_counter() < t0 + n / RATE:
                self._sample_tilt()
                time.sleep(0.002)

    def _sender_ok(self):
        return self._sender_thread.is_alive() and time.time() - self._beat < 1.0

    def _ensure_sender(self, why=''):
        """Restart the stick sender if it died or hangs. True if it was restarted."""
        if self._sender_ok():
            return False
        self.sender_restarts += 1
        print(f'  [link] stick sender {"dead" if not self._sender_thread.is_alive() else "stalled"}: restarting {why}')
        self._event('sender_restart', why=why, errors=self.sender_errors, n=self.sender_restarts)
        self._start_sender()
        return True

    def _event(self, name, **kw):
        if self.on_event:
            try:
                self.on_event(name, **kw)
            except Exception:
                pass

    def _motion_start(self, action, amount, frame, steering=0.0):
        if self.on_event is None:
            return None
        motion = dict(action=action, amount=amount, steer_deg=steering,
                      start_frame=frame.get('frame'), start_ms=frame.get('t_ms'))
        self._event('motion_start', **motion)
        return motion

    @staticmethod
    def _command_delta(first, last):
        heading = first.get('odo_yaw')
        if heading is None or not math.isfinite(heading):
            return None
        dx, dy = last['odo_x'] - first['odo_x'], last['odo_y'] - first['odo_y']
        c, s = math.cos(math.radians(heading)), math.sin(math.radians(heading))
        return c * dx + s * dy, -s * dx + c * dy

    def _motion_end(self, motion, first, last):
        if motion is None:
            return
        odo = self._command_delta(first, last)
        self._event('motion_end', **motion, end_frame=last.get('frame'), end_ms=last.get('t_ms'),
                    odo_mm=odo, start_yaw_deg=first.get('imu_yaw'), end_yaw_deg=last.get('imu_yaw'))

    def _cmd_watch(self, t_cmd, f, state):
        """Called every loop of a move while the sticks are non-zero. The robot echoes the command it got in
        every frame (vx, vy, w): if that stays 0 for CMD_CHECK_S, the sticks are not arriving. Restart the sender
        once; still nothing after CMD_DEAD_S more -> NoMotion. state: dict kept by the caller."""
        state.setdefault('seen', False)
        try:
            echo = abs(f['vx']) + abs(f['vy']) + abs(f['w']) > 1e-3
        except KeyError:
            state['seen'] = True                      # an old firmware without the echo: cannot tell
            return
        if echo or f.get('probe', 0):
            state['seen'] = True
            state.pop('restart_t', None)
            return
        if state.get('seen'):
            return                                    # it did move: slowing down at the end is fine
        now = time.time()
        if now - t_cmd < CMD_CHECK_S:
            return
        if 'restart_t' not in state:
            state['restart_t'] = now
            if not self._ensure_sender('no command echo'):
                self._event('cmd_not_arriving', s=round(now - t_cmd, 1), sender_errors=self.sender_errors)
                print('  [link] the robot does not echo the stick command: waiting')
        elif now - state['restart_t'] > CMD_DEAD_S:
            self.sticks = (0.0, 0.0, 0.0)
            raise NoMotion(f'the robot got no motion command for {now - t_cmd:.0f} s '
                           f'(stick sends failed {self.sender_errors} times, sender restarted {self.sender_restarts}x)')

    def _moved(self, amount, need, kind):
        """Count consecutive moves that went nowhere (|amount| < 2 when >= 15 was asked)."""
        if need >= 15 and abs(amount) < 2.0:
            self.no_motion_n += 1
            self._event('no_motion', kind=kind, need=round(need, 1), n=self.no_motion_n)
            if self.no_motion_n >= NO_MOTION_N:
                self.no_motion_n = 0
                raise NoMotion(f'{NO_MOTION_N} {kind}s in a row moved nothing')
        elif need >= 15:
            self.no_motion_n = 0

    def _sample_tilt(self):
        """Keep the accelerometer of every frame where the robot stands still on all six legs
        (no stick, no commanded motion, no probe). A turn of > 3 deg starts the buffer again: the slope
        along the body x axis depends on the heading."""
        f, t = self.link.frame, self.link.frame_time
        if f is None or t == self._tilt_t:
            return
        self._tilt_t = t
        try:
            ax, ay, yaw = f['ax'], f['ay'], f['imu_yaw']
            still = (self.sticks == (0.0, 0.0, 0.0) and abs(f['vx']) < 1e-3 and abs(f['vy']) < 1e-3
                     and abs(f['w']) < 1e-3 and not f.get('probe', 0))
        except KeyError:
            return                                   # an older firmware without these columns
        if not still or math.isnan(ax) or math.isnan(yaw):
            return
        if self._tilt_yaw is None or abs(yaw - self._tilt_yaw) > 3.0:
            self._tilt.clear()
            self._tilt_yaw = yaw
        self._tilt.append((ax, ay))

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

    def _wait_stopped(self, timeout=10, moved=True):
        """Wait for the robot's 'stopped' line. moved=False (no motion echoed during the move): it will never
        come, so do not wait (Dec 13: these 10 s waits made each dead walk take 22 s)."""
        if not moved:
            time.sleep(0.2)
            return
        try:
            self.link.wait_for('stopped: odo', timeout)
        except TimeoutError:
            pass                               # already stopped (nothing moved): fine

    def measure_yaw_drift(self, duration=30.0):
        """Measure residual gyro drift at the start of this lap on the stationary robot.
        Use one-second means so packet duplicates and bursts do not dominate the fit.
        """
        samples = {}
        first = self._frame()['frame']
        end = time.monotonic() + duration + 2
        rate = 0.0
        reason = 'insufficient frames'
        while time.monotonic() < end:
            f = self._frame()
            elapsed = (f['frame'] - first) * 0.02
            if elapsed >= duration:
                break
            if elapsed < 0 or any(abs(f[key]) > 1e-3 for key in ('vx', 'vy', 'w', 'probe')):
                reason = 'motion during stationary observation'
                samples.clear()
                break
            if math.isfinite(f['imu_yaw']):
                samples.setdefault(int(elapsed), {})[f['frame']] = (elapsed, f['imu_yaw'])
            time.sleep(0.04)
        bins = [(sum(t for t, _ in v.values()) / len(v), sum(y for _, y in v.values()) / len(v))
                for v in samples.values() if len(v) >= 4]
        if len(bins) >= 0.8 * duration:
            tm = sum(t for t, y in bins) / len(bins)
            ym = sum(y for t, y in bins) / len(bins)
            slope = sum((t-tm)*(y-ym) for t,y in bins) / sum((t-tm)**2 for t,y in bins)
            residual = max(abs(y - ym - slope*(t-tm)) for t,y in bins)
            if residual <= 0.15 and abs(slope) <= 0.05:
                rate, reason = slope * 60, 'stationary fit'
            else:
                reason = 'inconsistent stationary heading'
        self.start_stationary_rate = rate if reason == 'stationary fit' else None
        self.yaw_drift_dpm = rate
        self.yaw_offset_deg = 0.0
        self.yaw_reference_frame = first
        self._event('yaw_reference', frame0=first, rate_dpm=rate, bins=len(bins), reason=reason)
        return rate, first

    def frame_heading(self, frame):
        rate = getattr(self, 'yaw_drift_dpm', 0.0)
        if not hasattr(self, 'yaw_reference_frame'):
            return frame['imu_yaw']
        return frame['imu_yaw'] - self.yaw_offset_deg - rate * (frame['frame'] - self.yaw_reference_frame) / 3000.0

    def update_yaw_rate(self, rate):
        frame = self._frame()
        self.yaw_offset_deg = frame['imu_yaw'] - self.frame_heading(frame)
        self.yaw_reference_frame = frame['frame']
        self.yaw_drift_dpm = rate
        self._event('yaw_rate', frame0=frame['frame'], offset_deg=self.yaw_offset_deg, rate_dpm=rate)

    def yaw(self):
        y = self.frame_heading(self._frame())
        if math.isnan(y):
            raise RuntimeError('IMU heading not ready: let the robot stand still for 2 s')
        return y

    # ---------- floor slope -> walk scale ----------
    def standing_accel(self, seconds=2.0):
        """Stand still for `seconds` and return the mean standing (ax, ay, n frames), only frames
        from this wait."""
        self._tilt.clear()
        self._tilt_yaw = None
        time.sleep(seconds)
        pts = list(self._tilt)
        if not pts:
            return None
        return (sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts), len(pts))

    def floor_slope(self, min_n=20, wait=0.6):
        """Floor slope along the body x axis in deg, + = downhill ahead (nose down), from the last
        <= TILT_N standing frames on this heading (waits up to `wait` s for min_n of them).
        None if there are not even 5 (no frames, or an old firmware)."""
        end = time.time() + wait
        while len(self._tilt) < min_n and time.time() < end:
            time.sleep(0.02)
        pts = list(self._tilt)
        if len(pts) < 5:
            return None
        ax = sum(p[0] for p in pts) / len(pts)
        return -math.degrees(math.asin(clip((ax - TILT_B[0]) / GRAVITY, -1.0, 1.0)))

    def odo_scale(self, dist=1.0):
        """Real / commanded distance for a walk of `dist` mm (sign = direction) from here.
        Walking backward, the slope counts the other way (the downhill direction is behind)."""
        self.last_slope = None
        if self.odo_mode == 'fixed':
            return ODO_SCALE
        th = self.floor_slope()
        if th is None:
            return ODO_SCALE
        self.last_slope = th
        down = th if dist >= 0 else -th
        return clip(SCALE_S0 + SCALE_K * down, *SCALE_RANGE)

    # ---------- primitives ----------
    def ready(self):
        get_ready(self.link, self.gait)
        self._event('gait', gait=self.gait)
        # the gyro bias needs ~1.5 s of standing still. Dec 13 (exp5 on Windows): 10 of 11 starts stopped at
        # 6 s; wait up to IMU_READY_S and say what is missing
        t0 = time.time()
        warned = False
        while time.time() < t0 + IMU_READY_S:
            f = self._frame()
            if not math.isnan(f['imu_yaw']):
                return
            if not warned and time.time() > t0 + 6:
                print('  waiting for the IMU heading (keep the robot still; no frames with imu_yaw yet) ...')
                warned = True
            time.sleep(0.1)
        raise RuntimeError(f'IMU heading still not ready after {IMU_READY_S:.0f} s '
                           '(IMU wiring / power, or the robot was moving while the gyro bias was measured)')

    def turn(self, deg, tol=2.0, _retry=True, comp=True):
        """Turn deg (CCW +) in place, stopping on the gyro heading. Returns the turn measured by the gyro.
        comp: turns >= TURN_COMP_MIN then move back by the measured turn shift (undo_turn_shift)."""
        first = self._frame() if self.on_event is not None else None
        start = self.yaw()
        motion = self._motion_start('turn', deg, first)
        target = start + deg
        self._drain()
        end = time.time() + abs(deg) / self.w_max * 2 + 10
        t_cmd, watch = time.time(), {}
        while time.time() < end:
            err = target - self.yaw()
            if abs(err) < tol:
                break
            k = clip(abs(err) / 20.0, 0.25, 1.0)   # slow down over the last 20 deg
            self.sticks = (0.0, 0.0, -math.copysign(k, err))   # stick right = clockwise
            self._cmd_watch(t_cmd, self._frame(), watch)
            time.sleep(1 / RATE)
        self.sticks = (0.0, 0.0, 0.0)
        self._wait_stopped(moved=watch.get('seen', True) or abs(target - self.yaw()) < tol)
        if abs(deg) >= 5:
            done = abs(self.yaw() - start)
            if done < 0.5:
                self._moved(0.0, 15.0, 'turn')
            else:
                self.no_motion_n = 0
        err = target - self.yaw()
        if motion is not None:
            self._motion_end(motion, first, self._frame())
        if _retry and abs(err) > 3.0:             # the settle step overshot: one small correction
            self.turn(err, tol, _retry=False, comp=False)
        turned = self.yaw() - start
        if comp and _retry and abs(turned) >= TURN_COMP_MIN:
            self.undo_turn_shift(turned)
        return turned

    @staticmethod
    def turn_shift(turned):
        """Where an in-place turn of `turned` deg (CCW +) moved the body centre: TURN_SHIFT_R/_L
        scaled by |turned| / 90, rotated into the frame AFTER the turn (x forward, y left), mm."""
        sx, sy = TURN_SHIFT_R if turned < 0 else TURN_SHIFT_L
        k = abs(turned) / 90.0
        a = math.radians(-turned)                 # old frame -> new frame
        return (k * (sx * math.cos(a) - sy * math.sin(a)), k * (sx * math.sin(a) + sy * math.cos(a)))

    def undo_turn_shift(self, turned):
        """Feedforward compensation (like DRIFT_DEG for walk): move back by the shift the turn
        caused, so the body centre ends where it was before the turn. Returns the shift undone."""
        fx, fy = self.turn_shift(turned)
        print(f'  turn {turned:+.0f} deg moved the body ~({fx:+.0f} fwd, {fy:+.0f} left) mm: moving back')
        if abs(fx) > 10:
            self.walk(-fx)
        if abs(fy) > 10:
            self.strafe(-fy)
        return fx, fy

    def _heading(self, heading):
        """Target yaw for walk/strafe: the given absolute heading (X8: the wall direction, held
        across calls so small errors do not pile up), or the current yaw if None. More than 3 deg
        off -> turn there first."""
        if heading is None:
            return self.yaw()
        if abs(heading - self.yaw()) > 3.0:
            self.turn(heading - self.yaw())
        return heading

    def walk(self, dist, hold_heading=True, heading=None):
        """Walk dist mm forward (real distance, odo_scale() applied: the floor slope, or ODO_SCALE
        with odo_mode 'fixed'). Returns the real distance estimate.
        heading (X8): hold this absolute imu_yaw instead of the yaw at the start of this call."""
        yaw0 = self._heading(heading)
        scale = self.odo_scale(dist)                # measured standing, before the first step
        self.last_scale = scale
        f = self._frame()
        first = f
        x0, y0 = f['odo_x'], f['odo_y']
        need = abs(dist) / scale                    # commanded mm
        motion = self._motion_start('walk' if dist >= 0 else 'back', dist, first, self.drift_deg)
        self._drain()
        end = time.time() + need / self.v_max * 2 + 10
        t_cmd, watch = time.time(), {}
        while time.time() < end:
            f = self._frame()
            done = math.hypot(f['odo_x'] - x0, f['odo_y'] - y0)
            if done >= need:
                break
            if need > 1.0:
                self._cmd_watch(t_cmd, f, watch)
            ly = math.copysign(clip((need - done) / 40.0, 0.3, 1.0), dist)
            # stick left (lx < 0) against the slip. The slip is to the RIGHT forward AND backward (body tilt,
            # x3_odo 2026-11-28: walk(-50) x4 drifted 30-75 mm right with -ly*tan), so steer left both ways.
            lx = -abs(ly) * math.tan(math.radians(self.drift_deg))
            rx = 0.0
            if hold_heading and not math.isnan(f['imu_yaw']):
                rx = -clip((yaw0 - self.frame_heading(f)) / 10.0, -0.3, 0.3)   # small turn back to yaw0
            self.sticks = (lx, ly, rx)
            time.sleep(1 / RATE)
        self.sticks = (0.0, 0.0, 0.0)
        f = self._frame()
        self._wait_stopped(moved=watch.get('seen', True) or math.hypot(f['odo_x'] - x0, f['odo_y'] - y0) > 1.0)
        f = self._frame()
        dx, dy = f['odo_x'] - x0, f['odo_y'] - y0
        self.last_walk_odo = self._command_delta(first, f)
        self.last_translation_yaw = self.frame_heading(first)
        got = math.hypot(dx, dy)
        self._moved(got, need, 'walk')
        self._motion_end(motion, first, f)
        return got * scale

    def strafe(self, dist, hold_heading=True, heading=None):
        """Walk dist mm sideways, + = LEFT (toward the wall), on the commanded odometry with
        STRAFE_SCALE_L / _R (rough: check with a probe afterwards). Returns the estimate.
        heading: as in walk()."""
        yaw0 = self._heading(heading)
        f = self._frame()
        first = f
        x0, y0 = f['odo_x'], f['odo_y']
        scale = STRAFE_SCALE_L if dist > 0 else STRAFE_SCALE_R
        need = abs(dist) / scale
        motion = self._motion_start('strafe', dist, first)
        self._drain()
        end = time.time() + need / self.v_max * 2 + 10
        t_cmd, watch = time.time(), {}
        while time.time() < end:
            f = self._frame()
            done = math.hypot(f['odo_x'] - x0, f['odo_y'] - y0)
            if done >= need:
                break
            if need > 1.0:
                self._cmd_watch(t_cmd, f, watch)
            lx = -math.copysign(clip((need - done) / 40.0, 0.3, 1.0), dist)   # stick left (lx < 0) = left
            rx = 0.0
            if hold_heading and not math.isnan(f['imu_yaw']):
                rx = -clip((yaw0 - self.frame_heading(f)) / 10.0, -0.3, 0.3)
            self.sticks = (lx, 0.0, rx)
            time.sleep(1 / RATE)
        self.sticks = (0.0, 0.0, 0.0)
        f = self._frame()
        self._wait_stopped(moved=watch.get('seen', True) or math.hypot(f['odo_x'] - x0, f['odo_y'] - y0) > 1.0)
        f = self._frame()
        got = math.hypot(f['odo_x'] - x0, f['odo_y'] - y0)
        self._moved(got, need, 'strafe')
        self.last_strafe_odo = self._command_delta(first, f)
        self.last_translation_yaw = self.frame_heading(first)
        self._motion_end(motion, first, f)
        return math.copysign(got * scale, dist)

    def _probe_once(self, side, thresh_ma, max_mm, lift_mm, v_fast, slow_from, reach, retry=False):
        """Send one probe and wait for its 'probe side=' result line. Returns the line, or None if
        it never came. X9 run 2026-11-29 17:39: the robot probed (frame log: contact at ext 41.6)
        but the result line was lost over WiFi (status gaps=1), and the 30 s TimeoutError ended
        the run. A probe can simply be done again, so probe() retries instead of giving up."""
        self._drain()
        try:
            self.link.probe(side, thresh_ma, max_mm, lift_mm, v_fast, slow_from, reach)
        except OSError as e:                         # a WiFi blip: probe() tries again
            print(f'  [link] probe send failed: {e!r}')
            time.sleep(0.5)
            return None
        try:
            line = self.link.wait_for('probe ', 3)   # "probe L: start" or "probe refused: ..."
        except TimeoutError:
            line = ''                                # the start line itself may be lost: wait on
        if 'refused' in line:
            if not retry:
                raise RuntimeError(line)
            time.sleep(2.0)                          # a retry can find the last probe still busy
            return None
        expected = f'probe side={side} '
        if line.startswith(expected):
            return line
        try:
            return self.link.wait_for(expected, PROBE_REPLY_S)   # high probes slide the body: ~15 s
        except TimeoutError:
            return None

    def probe(self, side='L', thresh_ma=150, max_mm=95, lift_mm=50, v_fast=20, slow_from=0, reach=None):
        """One wall probe. v_fast / slow_from (X8): go out at v_fast mm/s until ext = slow_from, then 20. Returns dict(contact, ext, gap); gap = wall distance in mm, None if no wall."""
        line = None
        for attempt in range(1 + PROBE_RETRIES):
            line = self._probe_once(side, thresh_ma, max_mm, lift_mm, v_fast, slow_from, reach,
                                    retry=attempt > 0)
            if line is not None:
                break
            self.lost_replies += 1
            print(f'  probe {side}: no reply within {PROBE_REPLY_S:.0f} s (lost over WiFi?), '
                  f'probing again ({attempt + 1}/{PROBE_RETRIES})')
        if line is None:
            raise TimeoutError(f'probe {side}: no reply after {1 + PROBE_RETRIES} tries')
        r = dict(kv.split('=') for kv in line.split()[1:] if '=' in kv)
        contact = r['contact'] == '1'
        ext = float(r['ext'])
        point = reported_point(r)
        if getattr(self, 'probe_model', 'legacy') == 'toe':
            if contact and point is None:
                raise RuntimeError(f'probe {side}: firmware did not report a finite commanded toe position')
            gap = point[1] - TOE_L2[1] if contact and side in ('L', 'A', 'P') else None
        else:
            gap = (ext - PROBE_OFFSET) / PROBE_SLOPE if contact else None
        x, y, z = (float(r[axis]) if r.get(axis, 'nan').lower() != 'nan' else None for axis in 'xyz')
        return dict(side=side, contact=contact, ext=ext, gap=gap, x=x, y=y, z=z,
                    contact_point=point if contact else None,
                    base=float(r['base']), peak=float(r['peak']), by=r['by'])

    def sweep(self, reach, max_mm=SWEEP_MAX, lift_mm=50):
        """X8: find where the wall on the left ENDS. L2 goes out `reach` mm to the left (past the
        old wall line), then sweeps backward from x = +SWEEP_X0 until it touches the wall's end face.
        Returns dict(state, past): state 'end' -> past = mm the body centre is already past the
        wall end (+ = the end is behind); 'wall' = touched while going out (the wall is still
        there, no end); 'none' = swept to x = SWEEP_X0 - max_mm and touched nothing."""
        r = self.probe('S', max_mm=max_mm, lift_mm=lift_mm, v_fast=FAST_V, slow_from=10, reach=reach)
        if r['contact'] and r['by'] == 'reach':
            return dict(state='wall', past=None, r=r)
        if r['contact']:
            past = (-r['contact_point'][0] if getattr(self, 'probe_model', 'legacy') == 'toe'
                    else r['ext'] - SWEEP_X0 - SWEEP_BIAS)
            return dict(state='end', past=past, r=r)
        return dict(state='none', past=None, r=r)

    def wall_angle(self, gap_guess=None, max_mm=None):
        """Angle to the left wall without walking: L2 probes PROBE_DX forward (A) and backward (P).
        Returns dict(deg, gap_a, gap_p) with deg > 0 = nose turned away from the wall
        (the front probe is farther), or None if either probe found no wall.
        2026-11-28 (runs 183719 / 205751, robot placed parallel by hand): the fast two-speed A/P
        gave A/P 49/32 and 14/36 mm ext -> +9.4 / -11.6 deg, and the turn made the robot crooked.
        A contact during the fast phase or right at the fast->slow switch is a current spike, not
        the wall. So A/P now always go out SLOWLY (gap_guess is ignored), a contact closer than
        the toe can be (gap < -5) is probed again, and an angle over AP_CHECK_DEG is measured a
        second time (a third if the two disagree, then the median)."""
        # A limited A/P is used at the known start wall only. Never use a
        # provisional angle or chain further probes after a limited miss.
        def one(side):
            if max_mm is not None:
                return self.probe(side, max_mm=max_mm)
            r = self.probe(side)
            if r['contact'] and r['gap'] < -5.0:          # touched "inside" the wall line: spike
                r = self.probe(side)
            return r

        def measure():
            a, p = one('A'), one('P')
            self.last_ap = (a['contact'], p['contact'])   # X8: which one missed (A miss = wall ends ahead)
            self.last_ap_gaps = (a['gap'], p['gap'])       # X8: None where it missed
            if not (a['contact'] and p['contact']):
                return None
            deg = math.degrees(math.atan2(a['gap'] - p['gap'], 2 * PROBE_DX)) - ANGLE_ZERO
            return dict(deg=deg, gap_a=a['gap'], gap_p=p['gap'])

        w = measure()
        if w is None or abs(w['deg']) <= AP_CHECK_DEG:
            return w
        if max_mm is not None:
            # A-P-A brackets the posterior touch. Translation appears as
            # disagreement between the two A readings; discard that angle.
            a = one('A')
            if not a['contact'] or abs(a['gap'] - w['gap_a']) > CONTACT_SIGMA:
                return None
            ga = (w['gap_a'] + a['gap']) / 2
            return dict(deg=math.degrees(math.atan2(ga - w['gap_p'], 2 * PROBE_DX)) - ANGLE_ZERO,
                        gap_a=ga, gap_p=w['gap_p'])
        tries = [w]
        w2 = measure()
        if w2 is None:
            return dict(w, provisional=True) if getattr(self, 'probe_model', 'legacy') == 'toe' else None
        tries.append(w2)
        if abs(w2['deg'] - w['deg']) > AP_AGREE_DEG:
            w3 = measure()
            if w3 is None:
                if getattr(self, 'probe_model', 'legacy') != 'toe':
                    return None
                return dict(min(tries, key=lambda x: abs(x['deg'])), provisional=True)
            tries.append(w3)
        tries.sort(key=lambda x: x['deg'])
        m = tries[len(tries) // 2] if len(tries) == 3 else dict(
            deg=(w['deg'] + w2['deg']) / 2, gap_a=(w['gap_a'] + w2['gap_a']) / 2, gap_p=(w['gap_p'] + w2['gap_p']) / 2)
        m['repeat_spread_deg'] = tries[-1]['deg'] - tries[0]['deg']
        print('  A/P re-measured: ' + ', '.join(f"{x['deg']:+.1f}" for x in tries) + f" deg -> {m['deg']:+.1f}")
        return m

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
