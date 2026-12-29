# Kinematic sim link (Dec 12-15, from the experiment threads): the stick commands are integrated into a
# true pose with hand-tuned scale/slip/turn-shift models. Kept for comparison with the MuJoCo link.
"""Offline stand-in for the robot link: integrates the stick commands into a true pose (with a
floor-slope walk scale and a rightward slip), streams frames with ax, answers probes by ray casting."""
import math, queue, random, threading, time

V_MAX = 0.38 * 150
W_MAX = 21.0
BX, BY = 0.02, 0.51


def seg_hit(o, d, a, b):
    """distance t along ray o + t d to segment a-b, or None"""
    ex, ey = b[0] - a[0], b[1] - a[1]
    den = d[0] * ey - d[1] * ex
    if abs(den) < 1e-9:
        return None
    wx, wy = a[0] - o[0], a[1] - o[1]
    t = (wx * ey - wy * ex) / den
    u = (wx * d[1] - wy * d[0]) / den
    return t if t >= 0 and 0 <= u <= 1 else None


import os

from utils.contact_geometry import TOE_L1, TOE_L2
GAIN_SD = float(os.environ.get('SIM_GAIN_SD', '0'))
WARP = float(os.environ.get('SIM_WARP', '1'))
SBIAS = float(os.environ.get('SIM_SBIAS', '0'))
DROP = float(os.environ.get('SIM_DROP', '0'))
KMUL = float(os.environ.get('SIM_KMUL', '1'))          # Dec 13c: action-dependent scale, real = KMUL*s*u - CALL_LOSS
CALL_LOSS = float(os.environ.get('SIM_CALL_LOSS', '0'))
CALL_LOSS_B = float(os.environ.get('SIM_CALL_LOSS_B', '0'))


class World:
    def __init__(self, seed=1, slip=None, slope=None, walls=None, heights=None):
        self.rng = random.Random(seed)
        self.heights = heights or {}      # wall index -> height mm (default: tall)
        self.walls = walls or [((-400, 285), (700, 285)), ((700, 285), (700, 900)), ((700, 900), (-400, 900))]
        # needed slip compensation (deg) and downhill slope (deg) as a function of heading (deg)
        self.slip = slip or (lambda h: 30.0 if abs(((h + 180) % 360) - 180) < 45 else 8.0)
        self.slope = slope or (lambda h: 0.8 * math.cos(math.radians(h)) - 0.3 * math.sin(math.radians(h)))

    def scale(self, heading_deg, back=False):
        th = self.slope(heading_deg + (180 if back else 0))
        if not hasattr(self, '_bias'):
            self._bias = {}
        b = int(((heading_deg + 15) % 360) // 30)        # per-heading floor bias (unknown to the model)
        if b not in self._bias:
            self._bias[b] = self.rng.gauss(0, SBIAS)
        return (1.03 + 0.16 * th + self._bias[b]) * (float(os.environ.get("BACKF", "0.93")) if back else 1.0)


class SimLink:
    def __init__(self, world=None):
        self.w = world or World()
        self.lines = queue.Queue()
        self.on_line = lambda t: None
        self.frame, self.frame_time = None, 0.0
        self.sticks = (0.0, 0.0, 0.0)
        self.X = self.Y = 0.0
        self.yaw = 0.0                 # true = imu, deg
        self.ox = self.oy = self.oyaw = 0.0
        self.probe_phase = 0
        self.moving = False
        self.still_t = 0.0
        self.last_id = None
        self.recording = False
        self.n_slip = None
        self.min_turn_clear = 1e9
        self.turn_start = 0.0
        self.turn_shift = None
        self.min_clear = 1e9
        self._stop = threading.Event()
        threading.Thread(target=self._loop, daemon=True).start()

    # ---- link API ----
    # Dec 13 lap 2 faults (set by run_dec12.py): 'sendfail' = the next stick send raises like the old UdpLink.send
    # did on a WiFi error (SystemExit); drop_until = sticks are lost until then (inf = for ever)
    fault = None
    drop_until = 0.0
    last_c = 0.0

    def send(self, line):
        f = line.split(',')
        if f[0] == 'C':
            if self.fault == 'sendfail':
                self.fault = None
                self.sticks = (0.0, 0.0, 0.0)
                raise SystemExit('cannot reach the robot at 192.168.4.1: [Errno 55] No buffer space available. '
                                 'Is this computer connected to the hexapod-xxxx WiFi?')
            if time.time() < self.drop_until:
                return
            self.sticks = (float(f[2]), float(f[3]), float(f[4]))
            self.last_c = time.time()

    def event(self, x):
        if x == 'Z':
            self.ox = self.oy = self.oyaw = 0.0

    def start_recording(self, folder='logs'):
        import os
        os.makedirs(folder, exist_ok=True)
        path = os.path.join(folder, time.strftime('%Y%m%d_%H%M%S') + '.csv')
        self._csv = open(path, 'w')
        self._tcsv = open(os.path.join(folder, 'truth_pose.csv'), 'w')   # sim only: true body pose per frame
        self._tcsv.write('frame,X,Y,yaw\n')
        self._csv_hdr = False
        self.recording = True
        return path

    def stop_recording(self):
        self.recording = False
        if getattr(self, '_csv', None):
            self._csv.close()
            self._csv = None
        if getattr(self, '_tcsv', None):
            self._tcsv.close()
            self._tcsv = None

    def close(self):
        self._stop.set()

    def wait_for(self, prefix, timeout):
        end = time.time() + timeout
        while time.time() < end:
            try:
                line = self.lines.get(timeout=0.05)
            except queue.Empty:
                continue
            if line.startswith(prefix):
                return line
        raise TimeoutError(prefix)

    def probe(self, side='L', thresh_ma=150, max_mm=95, lift_mm=50, v_fast=20, slow_from=0, reach=None):
        if side == 'B' and os.environ.get('SIM_OLD_FW'):
            return                              # old firmware: drops an unknown side without an answer
        threading.Thread(target=self._probe, args=(side, max_mm, reach, lift_mm), daemon=True).start()

    # ---- simulation ----
    def _log(self, t):
        self.lines.put(t)
        self.on_line(t)

    def _world(self, bx, by):
        c, s = math.cos(math.radians(self.yaw)), math.sin(math.radians(self.yaw))
        return (self.X + c * bx - s * by, self.Y + s * bx + c * by)

    def _dir(self, dx, dy):
        c, s = math.cos(math.radians(self.yaw)), math.sin(math.radians(self.yaw))
        return (c * dx - s * dy, s * dx + c * dy)

    def _cast(self, o_body, d_body, toe_h=0.0):
        o, d = self._world(*o_body), self._dir(*d_body)
        ts = [t for i, (a, b) in enumerate(self.w.walls)
              if self.w.heights.get(i, 1e9) > toe_h and (t := seg_hit(o, d, a, b)) is not None]
        return min(ts) if ts else None

    TOES = ((198.5, 130.2), (0.0, 237.9), (-198.5, 130.2), (198.5, -130.2), (0.0, -237.9), (-198.5, -130.2))
    TOE_NAMES = ('L1', 'L2', 'L3', 'R1', 'R2', 'R3')

    def toe_clearance(self):
        """(mm, toe name) of the standing toe closest to a wall: < ~10 mm = the leg hits it."""
        best = (1e9, None)
        for (bx, by), nm in zip(self.TOES, self.TOE_NAMES):
            if nm == 'L2':
                continue                     # L2 is the probing leg: it goes near the wall on purpose
            px, py = self._world(bx, by)
            for a, b in self.w.walls:
                vx, vy = b[0] - a[0], b[1] - a[1]
                t = max(0.0, min(1.0, ((px - a[0]) * vx + (py - a[1]) * vy) / (vx * vx + vy * vy)))
                d = math.hypot(px - a[0] - t * vx, py - a[1] - t * vy)
                if d < best[0]:
                    best = (d, nm)
        return best

    def clearance(self):
        best = 1e9
        for a, b in self.w.walls:
            ax_, ay_, bx_, by_ = a[0], a[1], b[0], b[1]
            vx, vy = bx_ - ax_, by_ - ay_
            t = max(0.0, min(1.0, ((self.X - ax_) * vx + (self.Y - ay_) * vy) / (vx * vx + vy * vy)))
            best = min(best, math.hypot(self.X - ax_ - t * vx, self.Y - ay_ - t * vy))
        return best

    def _toe_probe(self, side, max_mm, reach, lift, noise):
        """Ray cast along the firmware's commanded toe path, in body coordinates."""
        z = TOE_L2[2] + lift
        max_mm = max(10.0, min(max_mm, {'G': 135.0, 'S': 130.0}.get(side, 95.0)))

        def ray(x, y, dx, dy, limit, offset=0.0, why='thr'):
            # Cast from behind the standing toe along the same line so a toe
            # already across the wall registers a contact at zero extension.
            t = self._cast((x - 150 * dx, y - 150 * dy), (dx, dy), lift)
            if t is None or t - 150 > limit:
                return None
            ext = min(limit, max(0.0, t - 150 + noise))
            return ext + offset, (x + ext * dx, y + ext * dy, z), why

        if side in ('L', 'A', 'P'):
            return ray({'L': 0.0, 'A': 60.0, 'P': -60.0}[side], TOE_L2[1], 0, 1, max_mm)
        if side == 'H':
            return ray(TOE_L1[0], -TOE_L1[1], 1, 0, max_mm)
        if side in ('F', 'G'):
            x, y = TOE_L1[:2]
            fwd = max(40.0, min(reach or 75.0, 75.0))
            limit = min(max_mm, fwd) if side == 'G' else max_mm
            f = ray(x, y, 1, 0, limit)
            if f is None and side == 'G' and max_mm > fwd:
                f = ray(x + fwd, y, 0, 1, max_mm - fwd, offset=fwd)
            return f
        if side == 'S':
            out = min(70.0, max(0.0, reach or 0.0))
            f = ray(20.0, TOE_L2[1], 0, 1, out, why='reach')
            if f is not None:
                return 0.0, f[1], f[2]
            # The sweep starts outside the tracked wall and moves back along it.
            t = self._cast((20.0, TOE_L2[1] + out), (-1, 0), lift)
            if t is not None and t <= max_mm:
                ext = min(max_mm, max(0.0, t + noise))
                return ext, (20.0 - ext, TOE_L2[1] + out, z), 'thr'
        return None

    def _probe(self, side, max_mm, reach, lift_mm=50):
        self.probe_phase = 2
        self._log(f'probe {side}: start, thresh 150 mA, max {max_mm:.0f} mm, lift {lift_mm:.0f} mm')
        time.sleep(0.3 / WARP)
        noise = self.w.rng.gauss(0, 2.5)
        by, contact, ext = 'thr', False, max_mm
        point = None
        toe_model = getattr(self, 'probe_model', 'legacy') == 'toe'
        if toe_model and side in ('L', 'A', 'P', 'F', 'G', 'H', 'S'):
            hit = self._toe_probe(side, max_mm, reach, lift_mm, noise)
            if hit is not None:
                ext, point, by = hit
                contact = True
        elif side in ('L', 'A', 'P'):
            x = {'L': 0, 'A': 60, 'P': -60}[side]
            # toe height from the commanded lift (inverse of robot.lift_for)
            toe_h = 20 + (lift_mm - 42.5) * 35 / 20 if lift_mm <= 62.5 else 55 + (lift_mm - 62.5) * 45 / 42.5
            t = self._cast((x, 0.0), (0, 1), toe_h)      # from the body axis: a wall closer than
            t = t - 237.9 if t is not None else None      # the toe's start = touched at once
            if t is not None and 0.89 * t + noise <= max_mm:
                contact, ext = True, max(0.0, 0.89 * t + noise)
        elif side == 'F':
            t = self._cast((0.0, 130.2), (1, 0))
            t = t - 198.5 if t is not None else None
            if t is not None and 1.0641 * t + 13.27 + noise <= max_mm:      # real front probe line (exp2)
                contact, ext = True, max(0.0, 1.0641 * t + 13.27 + noise)
        elif side == 'G':                      # Dec 13: L1 forward `reach`, then left (ext = path length)
            fwd = reach if reach else 75.0
            t = self._cast((0.0, 130.2), (1, 0))
            t = t - 198.5 if t is not None else None
            if t is not None and t <= fwd and t + noise <= max_mm:
                contact, ext = True, max(0.0, t + noise)
            else:
                t2 = self._cast((225.5 + fwd, 130.2), (0, 1))
                if t2 is not None and fwd + t2 + 13.0 + noise <= max_mm:
                    contact, ext = True, fwd + t2 + 13.0 + noise
        elif side == 'R':
            t = self._cast((0.0, 130.2), (-1, 0))
            t = t - 198.5 if t is not None else None
            # Dec 13: the real rear probe line (exp2 ruler, calib/probe_gain.json): ext = 0.62 gap + 14
            if t is not None and 0.6213 * t + 14.04 + noise <= max_mm:
                contact, ext = True, max(0.0, 0.6213 * t + 14.04 + noise)
        elif side == 'B':                      # Dec 13: R3 backward (mirror of R); SIM_OLD_FW = no answer
            t = self._cast((0.0, -130.2), (-1, 0))
            t = t - 198.5 if t is not None else None
            a3 = float(os.environ.get('SIM_R3A', '1.30'))   # Dec 13: lap 2 says R3's line is ~1.30 g + b, not L3's 0.62
            if t is not None and a3 * t + 14.04 + noise <= max_mm:
                contact, ext = True, max(0.0, a3 * t + 14.04 + noise)
        elif side == 'S':
            out = 22.5 + reach / 0.89 + 22.5     # roughly to 260.4 + reach
            t = self._cast((20, 237.9), (0, 1))
            if t is not None and t <= out:
                contact, ext, by = True, 0.89 * t, 'reach'
            else:
                t = self._cast((20, 260.4 + reach), (-1, 0))
                if t is not None and t + 9.5 <= max_mm:
                    contact, ext = True, t + 9.5 + noise
        kf = int(os.environ.get('SIM_FALSE_F', '0'))     # Dec 14 lap 5: every k-th F probe a false current contact
        if side == 'F' and kf:
            self._fcount = getattr(self, '_fcount', 0) + 1
            if self._fcount % kf == 0:
                print(f'      SIM: false F contact (ext 18, true {ext:.1f} contact {int(contact)})', flush=True)
                contact, ext, by = True, 18.0, 'current'
                if toe_model:
                    point = (TOE_L1[0] + ext, TOE_L1[1], TOE_L1[2] + lift_mm)
        self.probe_phase = 0
        if self.w.rng.random() < DROP:
            print(f'      SIM: probe {side} result line dropped', flush=True)
            return
        if toe_model and not contact:
            by = 'max_reach'
        x, y, z = point if point is not None else (math.nan,) * 3
        self._log(f'probe side={side} contact={int(contact)} ext={ext:.1f} '
                  f'x={x:.1f} y={y:.1f} z={z:.1f} base=600 peak=800 by={by}')

    def _loop(self):
        dt = 0.02
        cols = ['frame', 't_ms', 'vx', 'vy', 'w', 'odo_x', 'odo_y', 'odo_yaw', 'ax', 'ay', 'az', 'imu_yaw', 'probe', 'probe_ext']
        k = 0
        while not self._stop.is_set():
            k += 1
            if time.time() - self.last_c > 0.5 / WARP:    # the ESP32 stops when the sticks stop coming
                self.sticks = (0.0, 0.0, 0.0)
            lx, ly, rx = self.sticks
            vx, vy, w = ly * V_MAX, -lx * V_MAX, -rx * W_MAX
            if self.probe_phase:
                vx = vy = w = 0.0
            # commanded odometry
            c, s = math.cos(math.radians(self.oyaw)), math.sin(math.radians(self.oyaw))
            self.ox += (c * vx - s * vy) * dt
            self.oy += (s * vx + c * vy) * dt
            self.oyaw += w * dt
            # truth
            if abs(vx) > 1:
                if self.n_slip is None:
                    self.n_slip = self.w.slip(self.yaw) + self.w.rng.gauss(0, float(os.environ.get("SIM_SLIP_SD", "3")))
                    self.gain = max(0.6, self.w.rng.gauss(1.0, GAIN_SD))   # per-walk slip variance
                    if getattr(self, 'force_gain', None):
                        self.gain, self.force_gain = self.force_gain, None
                    # Dec 13: every FORWARD walk call starts by losing ~this (laps 1+2: forward real = 1.32 u - 12,
                    # backward 0.75 u with no offset)
                    self.loss_left = CALL_LOSS if vx > 0 else CALL_LOSS_B
                sc = self.w.scale(self.yaw, back=vx < 0) * getattr(self, 'gain', 1.0) * KMUL
                fwd = vx * sc
                if getattr(self, 'loss_left', 0.0) > 0:
                    cut = min(self.loss_left, 0.7 * abs(fwd) * dt)
                    self.loss_left -= cut
                    fwd -= math.copysign(cut / dt, fwd)
                lat = abs(fwd) * (vy / abs(vx) - math.tan(math.radians(self.n_slip)))
            elif abs(vy) > 1:
                fwd, lat = 0.0, vy * (0.6 if vy > 0 else 0.83)
            else:
                fwd = lat = 0.0
                self.n_slip = None
            c, s = math.cos(math.radians(self.yaw)), math.sin(math.radians(self.yaw))
            self.X += (c * fwd - s * lat) * dt
            self.Y += (s * fwd + c * lat) * dt
            self.yaw += w * dt
            if k % 5 == 0:
                cl = self.clearance()
                self.min_clear = min(self.min_clear, cl)
                tc = self.toe_clearance()
                if tc[0] < getattr(self, 'min_toe', (1e9, None))[0]:
                    self.min_toe = tc
                if abs(w) > 1e-6:
                    self.min_turn_clear = min(self.min_turn_clear, cl)
            mv = abs(vx) + abs(vy) + abs(w) > 1e-6
            if mv:
                if not self.moving:
                    self.turn_start = self.yaw
                if abs(vx) + abs(vy) > 1e-6:
                    self.turn_start = self.yaw           # only a pure turn counts
                self.moving, self.still_t = True, 0.0
            elif self.moving:
                self.still_t += dt
                if self.still_t > 0.15:
                    self.moving = False
                    turned = self.yaw - self.turn_start
                    big = abs(turned) >= float(os.environ.get("SIM_SHIFT_MIN", "45"))
                    # SIM_STEP_KX/KY: a smaller (stepped) right turn shifts the body too; real laps 1+2 give
                    # about (+7, -45) mm per 90 deg (single big turns: TURN_SHIFT_R (-37.5, -50))
                    kx, ky = (1.0, 1.0) if big else (float(os.environ.get("SIM_STEP_KX", "0")), float(os.environ.get("SIM_STEP_KY", "0")))
                    if (kx or ky) and abs(turned) >= 3.0 and self.turn_shift is not None:
                        fx, fy = self.turn_shift(turned)
                        fx, fy = fx * kx, fy * ky
                        c2, s2 = math.cos(math.radians(self.yaw)), math.sin(math.radians(self.yaw))
                        self.X += c2 * fx - s2 * fy
                        self.Y += s2 * fx + c2 * fy
                    self._log(f'stopped: odo x={self.ox:.1f} mm y={self.oy:.1f} mm yaw={self.oyaw:.1f} deg')
            th = self.w.slope(self.yaw)
            ax = BX - 9.81 * math.sin(math.radians(th)) + self.w.rng.gauss(0, 0.03)
            vals = [k, k * 20, vx, vy, w, self.ox, self.oy, self.oyaw, ax, BY, 9.8, self.yaw, self.probe_phase, 0]
            self.frame = dict(zip(cols, map(float, vals)))
            self.frame_time = time.time()
            if self.recording and getattr(self, '_csv', None):
                if not self._csv_hdr:
                    self._csv.write(','.join(cols) + '\n')
                    self._csv_hdr = True
                self._csv.write(','.join(f'{v:.3f}' for v in vals) + '\n')
                if getattr(self, '_tcsv', None):
                    self._tcsv.write(f'{k},{self.X:.2f},{self.Y:.2f},{self.yaw:.3f}\n')
            time.sleep(dt / WARP)
