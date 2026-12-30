"""Run and record one mapping lap for exp3_baseline.py or exp4_formal.py.

The X9 follower uses side and front probes to stay beside the walls, negotiate
corners and check loop closure. Each run records telemetry, probe results,
motion calls and wall indices. The formal ripple run solves a factor graph
offline from those logs. Legacy corner and edge calibration are opt-in.
"""
import argparse
import builtins
import math
from contextlib import contextmanager
import os
import time
import traceback

import x8_follow as x8
import x9_loop
from utils import calib
from utils import corner_cal
from utils import live_view
from utils.corner_cal import CAL_N, CAL_STEP, CornerCal, merge
from utils.esp_link import add_link_args, open_link
from utils.robot import Robot, NoMotion
from utils.runlog import RunLog, module_constants

R3_CHECK_S = 12.0    # s: wait for the R3 test probe's answer (old firmware never answers)
BOOK_MAX = 300.0     # mm: never move the pose more than this for one calibration block (lap 1 max ~320)
BOOK_C_RANGE = (35.0, 150.0)   # deg: corner turns where the oblique-wall term is applied (cot), else 0
OBLIQUE_S_MIN = 70.0     # deg: front calibration at a corner flatter than this -> its s is not used (lap 1
                         # I->J 60 deg: lateral drift x cot(c) made s 0.99 +- 0.16 vs rear 1.21 +- 0.05)
SQUARE_RANGE = (35.0, 150.0)   # deg: corners where the body squares to the old wall for the rear calibration
REAR_TOE_SPAN = 260.4    # mm: L3 to R3 toe, across the body (y = +-130.2)
REAR_AP_OK = 1.5         # deg: rear A/P residual accepted as square
REAR_AP_ITERS = 3
REAR_AP_MAX = 10.0       # deg: a larger rear A/P angle after the IMU square is not believed


class ExpFollower(x9_loop.LoopFollower):
    def __init__(self, bot, a, run, cal=False):
        super().__init__(bot, a)
        self.rlog = run
        self.widx = 0                       # wall index (0 = start wall), +1 at every corner turn
        run.ctx['wall'] = 0
        self._cal_along = 0.0               # signed forward mm of the calibration walks (dead reckoning)
        self._cal_lat = 0.0                 # signed sideways mm (+ = left) of every strafe (dead reckoning)
        self._pending_f = None              # front block's sideways move + heading, finished once c is known
        self._r3 = None                     # R3 rear probe in the firmware? (asked at the first rear calibration)
        self.cal = CornerCal(bot, self._cal_walk, run, n=a.cal_n, step=a.cal_step,
                             between=self.cal_keep_wall, along=lambda: self._cal_along,
                             lat=lambda: self._cal_lat) if cal else None
        if self.cal is not None:
            self.cal.pairs = getattr(a, 'cal_pairs', corner_cal.PAIR_N)
            self.cal.match = getattr(a, 'cal_match', corner_cal.MATCH_N)
            self.cal.match_step = a.step             # the same walk call as along the wall
        self.scales = {}                    # wall index -> {'start': rear result, 'end': front result}

    def log(self, **kw):
        super().log(**dict(kw))
        self.rlog.ev('step', k=self.k, **kw)

    def mark(self):
        """x9 calls this right before every corner turn: from here on contacts are on the next wall."""
        super().mark()
        self.widx += 1
        self.rlog.ctx['wall'] = self.widx
        self.rlog.ev('turn_start', yaw=round(self.bot.yaw(), 2))

    def cancel_turn(self):
        self.rlog.ev('turn_abort')
        super().cancel_turn()
        self.widx -= 1
        self.rlog.ctx['wall'] = self.widx

    def _cal_walk(self, d):
        real = self.walk(d)
        if real is not None:
            self._cal_along += math.copysign(abs(real), d)
        return real

    def strafe(self, dist):
        d = super().strafe(dist)
        self._cal_lat += d
        return d

    @staticmethod
    def _cot(c):
        c = abs(c)
        return 1.0 / math.tan(math.radians(c)) if BOOK_C_RANGE[0] <= c <= BOOK_C_RANGE[1] else 0.0

    def _shift(self, corr, h_deg):
        corr = max(-BOOK_MAX, min(BOOK_MAX, corr))
        h = math.radians(h_deg)
        self.pose[0] += corr * math.cos(h)
        self.pose[1] += corr * math.sin(h)
        return corr

    def book_cal(self, res, c=None):
        """Dec 13: a calibration block is closed-loop on the end wall, so its net move along the heading is
        known from the probe gaps. Odometry got it wrong by 50-300 mm per block in lap 1 (backward steps
        over-counted ~40 %), which made every wall short. Move the dead-reckoned pose by the difference."""
        b = res.get('book') if res else None
        if not b:
            return
        want = b['corr_mm']
        if res['side'] == 'R' and c is not None:        # rear wall = the old wall, at turn c to the heading
            want += b['lat_mm'] * self._cot(c)
        h = self._heading()
        corr = self._shift(want, h)
        if res['side'] == 'F':                         # the front wall's angle is known after the turn
            self._pending_f = (b['lat_mm'], h, res)
        self.log(ev='cal_booked', side=res['side'], probe=b['probe_mm'], odo_mm=b['odo_mm'], lat=b['lat_mm'],
                 corr=round(corr, 1), clipped=int(corr != want))

    @contextmanager
    def control_side_probes(self):
        previous = self.rlog.ctx.get('side_witness')
        with super().control_side_probes():
            self.rlog.ctx['side_witness'] = True
            try:
                yield
            finally:
                if previous is None:
                    del self.rlog.ctx['side_witness']
                else:
                    self.rlog.ctx['side_witness'] = previous

    def observe_wall_drift(self):
        self.rlog.ctx['drift_observation'] = True
        try:
            super().observe_wall_drift()
        finally:
            del self.rlog.ctx['drift_observation']

    def concave(self, fgap, *, front_hint=None):
        first = -x9_loop.TURN_STEP
        if getattr(self.a, 'end_ap', True):
            # Dec 13 sim: lateral slip (10-15 % per walk) leaves a wall's ANGLE to its A/P readings; the settle
            # A/P at the wall's start was the only one. One more A/P at its end pins the angle (two probes).
            w = self.bot.wall_angle(self.last_gap)
            self.log(ev='end_ap', deg=round(w['deg'], 1) if w else None,
                     gap_a=round(w['gap_a'], 1) if w else None, gap_p=round(w['gap_p'], 1) if w else None)
            if self.toe_contacts and w and -x9_loop.TURN_STEP < w['deg'] < -x9_loop.SHALLOW_MIN:
                first = w['deg']
        if self.cal is not None:
            print(f'  corner calibration, front leg: wall {self.widx}')
            res = self.cal.run('F')
            self.book_cal(res)
            self.scales.setdefault(self.widx, {})['end'] = res
            if res['last_gap'] is not None:
                fgap = res['last_gap']          # where the wall ahead is now (calibration moved the body)
        return super().concave(fgap, first=first, front_hint=front_hint)

    def record_corner(self, corner):
        # Keep the map and event stream in sync if side reacquisition stops.
        super().record_corner(corner)
        self.rlog.ev('corner', **corner)

    def settle(self, kind, yaw_old, w=None):
        shallow, self._shallow = self._shallow, False
        count = len(self.corners)
        ok = super().settle(kind, yaw_old, w)
        if len(self.corners) > count:
            if self._pending_f is not None:            # front block on an oblique wall: -l * cot|c|
                lat, h, fres = self._pending_f
                self._pending_f = None
                c_ = self.corners[-1]['corner_deg']
                extra = -lat * self._cot(c_)
                if abs(extra) > 0.5:
                    self.log(ev='cal_booked_oblique', side='F', lat=lat, corr=round(self._shift(extra, h), 1))
                if fres.get('ok') and abs(c_) < OBLIQUE_S_MIN:
                    fres['ok'], fres['why'] = False, 'oblique'
                    self.rlog.ev('cal_oblique', side='F', corner=c_, s_fwd=fres.get('s_fwd'))
                    print(f'  front calibration s not used: end wall {abs(c_):.0f} deg off square')
        if not ok:
            return ok
        if self.closed:
            self.rlog.ev('loop_closed', corners=len(self.corners), kind=self.kind)
        elif kind == 'concave' and self.cal is not None and not shallow:
            print(f'  corner calibration, rear leg: wall {self.widx}')
            res = self.rear_block(self.corners[-1]['corner_deg'] if self.corners else -90.0)
            self.scales.setdefault(self.widx, {})['start'] = res
            g = self.reacquire()                # the calibration moved along the wall: find it again
            if g is None:
                print('  lost the wall after the rear calibration: stopping')
                return False
            self.keep_gap(g)
        return ok

    # ---------- Dec 13: square to the old wall with L3 + R3, calibrate with R3, turn back ----------
    def r3_ok(self):
        """Does the firmware have the R3 backward probe ('B', Dec 13)? Asked once with a short probe; an
        older firmware drops the line without an answer."""
        if self._r3 is None:
            if getattr(self.a, 'rear_probe', 'auto') == 'R':
                self._r3 = False
            else:
                import utils.robot as rm
                old = rm.PROBE_REPLY_S
                rm.PROBE_REPLY_S = R3_CHECK_S
                try:
                    line = self.bot._probe_once('B', corner_cal.REAR_THRESH, 15, corner_cal.CAL_LIFT, 20, 0, None)
                except Exception:
                    line = None
                finally:
                    rm.PROBE_REPLY_S = old
                self._r3 = line is not None
                self.rlog.ev('r3_probe', available=int(self._r3))
                print(f'  R3 rear probe: {"yes" if self._r3 else "no (old firmware): L3 only, no squaring"}')
        return self._r3

    def rear_ap(self):
        """Square the body to the wall behind with L3 ('R') and R3 ('B'). Returns the residual (deg) or
        None if a rear toe missed. Left toe nearer the wall = body turned CCW: turn by -angle.
        At corners under ~60 deg the squared body points L3 at the corner, where it can touch the NEW wall
        (sim, Dec 13): then the reading does not follow the turn. So a correction is kept only if the next
        A/P agrees (|angle| at least halved); otherwise it is turned back and the IMU square is used."""
        def read():
            gl = self.cal.stop_probe('R')
            gr = self.cal.stop_probe('B')
            ang = math.degrees(math.atan2(gr - gl, REAR_TOE_SPAN)) if gl is not None and gr is not None else None
            self.log(ev='rear_ap', gap_l3=None if gl is None else round(gl, 1),
                     gap_r3=None if gr is None else round(gr, 1), angle=None if ang is None else round(ang, 1))
            return ang
        ang = read()
        for i in range(REAR_AP_ITERS):
            if ang is None or abs(ang) <= REAR_AP_OK:
                return ang
            if abs(ang) > REAR_AP_MAX:
                self.log(ev='rear_ap_untrusted', angle=round(ang, 1), why='too_big')
                return None
            t = self.bot.turn(-ang)
            new = read()
            if new is None or abs(new) > abs(ang) / 2:
                self.bot.turn(-t)                # the reading did not follow the turn: undo it
                self.log(ev='rear_ap_untrusted', angle=round(ang, 1), after=None if new is None else round(new, 1))
                return None
            ang = new
        return ang

    def rear_block(self, c):
        """Rear calibration after a concave corner c (deg, < 0). With R3: turn the rest of the way to
        square with the old wall (90 - |c|), rear A/P (L3 + R3), calibrate with R3, turn back parallel to
        the new wall, A/P with L2 (need_align). Without R3 (old firmware) or at odd angles: L3 as before."""
        if not (self.r3_ok() and SQUARE_RANGE[0] <= abs(c) <= SQUARE_RANGE[1]):
            res = self.cal.run('R')
            self.book_cal(res, c)
            return res
        yaw_wall = self.wall_yaw
        delta = -90.0 - c                        # CCW +: c = -60 -> turn -30 more
        if abs(delta) > 2.0:
            self.bot.turn(delta)
        ang = self.rear_ap()
        self.wall_yaw = self.bot.yaw()           # square to the old wall: the calibration walks hold this
        self.log(ev='rear_square', corner=c, turned=round(delta, 1), residual=ang)
        res = self.cal.run('R', probe='B')       # R3: the open side, always on the old wall
        self.book_cal(res, -90.0)
        back = x9_loop.x9_close.wrap(yaw_wall - self.bot.yaw())
        if abs(back) > 2.0:
            self.bot.turn(back)
        self.wall_yaw = yaw_wall
        self.need_align = True                   # side A/P with L2 before walking on
        return res

    def reacquire(self, tries=None):
        """Find the wall on the left again after calibration moves: side probe, strafe in (--seek)
        while it misses. The wall must be there (we are beside it, or just turned onto it after a
        concave corner, Sean 2026-11-29), so a miss means "drifted away", never "wall ended".
        Returns the gap, or None if --seek-max of strafing found nothing."""
        moved = 0.0
        while True:
            r = self.side()
            if r['contact']:
                return r['gap']
            if moved >= self.a.seek_max:
                return None
            moved += abs(self.strafe(self.a.seek))
            self.log(ev='cal_reacquire', moved=round(moved))

    def cal_keep_wall(self):
        """Between calibration round trips: keep the wall on the left within reach. True = moved."""
        n0 = len(self.steps)
        g = self.reacquire()
        moved = any(st.get('ev') == 'cal_reacquire' for st in self.steps[n0:])
        if g is not None and not x8.EKF_BAND[0] <= g <= 45.0:
            self.keep_gap(g, tries=1)
            moved = True
        return moved or g is None

    def scale_rows(self):
        """One row per wall: rear (start) / front (end) calibration and the merged s (Sean's rule)."""
        rows = []
        for w in sorted(self.scales):
            st, en = self.scales[w].get('start'), self.scales[w].get('end')
            def pick(r):
                return dict(s=r['s_fwd'], sem=r['sem']) if r and r['ok'] else None
            m = merge(pick(st), pick(en))
            rows.append(dict(wall=w,
                             s_start=st['s_fwd'] if st else None, sem_start=st['sem'] if st else None,
                             n_start=st['n_fwd'] if st else None,
                             s_end=en['s_fwd'] if en else None, sem_end=en['sem'] if en else None,
                             n_end=en['n_fwd'] if en else None,
                             s_wall=m['s'] if m else None, sem_wall=m['sem'] if m else None,
                             from_=('both' if m and m['parts'] == 2 else
                                    'start' if pick(st) else 'end' if pick(en) else 'none')))
        return rows


def parse(desc, cal):
    ap = argparse.ArgumentParser(description=desc)
    ap.add_argument('--step', type=float, default=x8.FRONT_SAFE)
    ap.add_argument('--side-every', type=int, default=2)
    ap.add_argument('--gap', type=float, help='target side gap in mm (formal toe model: 40; legacy: 25)')
    ap.add_argument('--trend', type=float, default=0.15)
    ap.add_argument('--gap-tol', type=float, default=10)
    ap.add_argument('--turn-room', type=float, default=x8.TOE_RADIUS + 30)
    ap.add_argument('--enter-max', type=float, default=600)
    ap.add_argument('--enter-strafe', action='store_true')
    ap.add_argument('--clear-short', type=float, default=x9_loop.CLEAR_SHORT)
    ap.add_argument('--seek', type=float, default=40)
    ap.add_argument('--seek-max', type=float, default=250)
    ap.add_argument('--corners', type=int, default=0 if cal else 14, help='optional corner limit (0: continue until closure)')
    ap.add_argument('--max-steps', type=int, default=0 if cal else 400,
                    help='optional control-pass limit (0 disables); a successful run ends at loop closure')
    ap.add_argument('--front-end', choices=['direct', 'ekf'], default='ekf',
                    help='direct side-gap feedback or online GapEKF')
    ap.add_argument('--short-probes', action=argparse.BooleanOptionalAction, default=None,
                    help='verify the side gap with short strokes (default for formal Ripple EKF tracking)')
    ap.add_argument('--right-probe', action=argparse.BooleanOptionalAction, default=None,
                    help='pair left and right forward probes at each stop (default on formal hardware; requires H)')
    ap.add_argument('--fixed-side-rate', action='store_true',
                    help='use the same scheduled side-probe interval for front-end comparisons')
    ap.add_argument('--gap-model', choices=['kinematic', 'sim'], default=None,
                    help='GapEKF motion prediction (default: sim for formal ripple runs with fixed odometry)')
    ap.add_argument('--gate', type=float, default=x8.EKF_GATE)
    ap.add_argument('--odo', choices=['slope', 'fixed'], default='fixed')
    height = ap.add_mutually_exclusive_group()
    height.add_argument('--no-height', dest='height', action='store_false', help='skip the wall-height diagnostic')
    height.add_argument('--height', action='store_true', help='run the legacy wall-height diagnostic')
    ap.set_defaults(height=None)
    ap.add_argument('--gait', choices=['tripod', 'ripple', 'wave'], default='ripple',
                    help='walking gait (default ripple: no per-call start/stop surge)')
    ap.add_argument('--front-probe', choices=['G', 'F'], default='G',
                    help='G = L-path front probe for shallow corners (Dec 13 firmware); F = straight (older firmware)')
    ap.add_argument('--no-end-ap', dest='end_ap', action='store_false',
                    help='skip the A/P on the old wall at each concave corner (before the calibration)')
    ap.add_argument('--truth', default=None if cal else 'dec12_course.json',
                    help='optional tape measurements for display and scoring')
    ap.add_argument('--no-view', action='store_true',
                    help='no live map window (the view is still recorded: python3 -m utils.live_view <run>)')
    if cal:
        # Dec 18 (Sean, after the advisor meeting): no corner calibration by default. It took ~30 % of a lap, its s
        # did not match the walls' (15 % low, +-15 %), the back-and-forth disturbs the odometry, and s_i leaves
        # the factor graph. --corner-cal brings the old front/rear calibration blocks back.
        ap.add_argument('--legacy-probes', action='store_true',
                        help='use the old fitted probe model for comparisons')
        ap.add_argument('--corner-cal', action='store_true',
                        help='calibrate at concave corners (front F / rear R blocks), off by default since Dec 18')
        ap.add_argument('--cal-n', type=int, default=CAL_N, help='round trips per corner calibration')
        ap.add_argument('--cal-step', type=float, default=CAL_STEP, help='mm per calibration move')
        ap.add_argument('--rear-probe', choices=['auto', 'R'], default='auto',
                        help='auto: square with L3 + R3 and calibrate with R3 if the firmware has it; R: L3 only')
        ap.add_argument('--approach-tries', type=int, default=corner_cal.APPROACH_TRIES,
                        help='approach moves toward the end wall at most, then skip that calibration')
        ap.add_argument('--approach-min-gain', type=float, default=corner_cal.APPROACH_MIN_GAIN,
                        help='mm: an approach move that shrinks the gap less than this counts as stalled')
        ap.add_argument('--approach-stall-n', type=int, default=corner_cal.APPROACH_STALL_N,
                        help='skip the calibration after this many stalled approach moves in a row')
        ap.add_argument('--cal-match', type=int, default=corner_cal.MATCH_N,
                        help='front calibration: this many matched steps (back off to ~72 mm, one --step walk in), '
                             '0 = the old approach + --cal-n round trips')
        ap.add_argument('--cal-pairs', type=int, default=corner_cal.PAIR_N,
                        help='front calibrations end with this many equal-move pairs (rev / cont), 0 = none')
        # Dec 18: off by default. Its s was 15 % low and +-15 % per shot (laps 4, 9), and its back-and-forth
        # at the convex corner lost the wall end in the sim (edge_cal_lost)
        ap.add_argument('--edge-cal', type=int, default=0,
                        help='convex corners: sweep calibrations of the wall just ended (sweep, step, sweep), 0 = none')
        ap.add_argument('--no-backend', action='store_true', help='skip the offline back end at the end')
    add_link_args(ap)
    a = ap.parse_args()
    formal_gait = a.gait == 'ripple' or (a.short_probes and a.gait == 'tripod')
    if a.gap_model is None:
        a.gap_model = 'sim' if a.front_end == 'ekf' and cal and formal_gait and a.odo == 'fixed' else 'kinematic'
    if a.gap_model == 'sim' and (not formal_gait or a.odo != 'fixed'):
        ap.error('--gap-model sim requires fixed odometry and ripple, or tripod with --short-probes')
    if a.front_end == 'direct' and a.gap_model == 'sim':
        ap.error('--gap-model sim requires --front-end ekf')
    formal = cal and not (a.legacy_probes or a.corner_cal or a.edge_cal or a.odo != 'fixed' or not formal_gait)
    a.probe_model = 'toe' if formal else 'legacy'
    if formal and not 0 < a.step <= x8.FRONT_SAFE:
        ap.error(f'formal forward steps must be positive and at most {x8.FRONT_SAFE:g} mm between front checks')
    if a.height is None:
        a.height = not formal
    if a.gap is None:
        # Command-space clearance. Leave room for servo deflection and the sweep's 70 mm reach.
        a.gap = 40.0 if formal else 25.0
    short_compatible = (formal and a.gap_model == 'sim' and a.front_end == 'ekf'
                        and 0 < a.gap_tol < a.gap and a.gap + a.gap_tol <= x8.EKF_BAND[1])
    if a.short_probes is None:
        a.short_probes = bool(short_compatible and a.gait == 'ripple')
    elif a.short_probes and not short_compatible:
        ap.error('--short-probes requires formal toe EKF with simulation odometry, positive gap tolerance smaller than the target, '
                 'and gap + tolerance <= 55 mm')
    a.ctrl = a.front_end
    if not cal:
        a.cal_n, a.cal_step, a.no_backend = 0, 0.0, True
    else:
        corner_cal.APPROACH_TRIES = a.approach_tries
        corner_cal.APPROACH_MIN_GAIN = a.approach_min_gain
        corner_cal.APPROACH_STALL_N = a.approach_stall_n
    return a


def run_lap(name, desc, cal):
    a = parse(desc, cal)
    toe_model = a.probe_model == 'toe'
    model = dict(calib.NO_PRIOR_MODEL) if toe_model else calib.apply_slope_model()
    gains = None if toe_model else calib.probe_gain()
    link = open_link(a)
    ray_only_mujoco = hasattr(link, 'sim') and (
        os.environ.get('SIM_PHYS_PROBE') != '1' or os.environ.get('SIM_FORCE_READOUT') != '1')
    if a.right_probe is None:
        a.right_probe = toe_model and not ray_only_mujoco
    if a.right_probe and ray_only_mujoco:
        link.close()
        raise ValueError('--right-probe in MuJoCo requires physical probes and force readout')
    run = RunLog(name, link, a)
    bot = Robot(link, folder=run.dir, gait=a.gait)
    bot.odo_mode = a.odo
    bot.probe_model = link.probe_model = a.probe_model
    bot.on_event = lambda name, **kw: run.ev(name, **kw)     # Dec 13: sender restarts, dead moves
    run.attach(bot)
    import utils.robot as robot_mod
    run.add_config(probe_model=a.probe_model, slope_model=model, probe_gain=gains, frames=bot.log_path,
                   robot=module_constants(robot_mod), x8=module_constants(x8), x9=module_constants(x9_loop))
    print(f'run folder -> {run.dir}')
    print(f'slope model: s = {model["A"]:.3f} + {model["B"]:.3f} * theta  ({model["source"]})')
    fol = ExpFollower(bot, a, run, cal=cal and getattr(a, 'corner_cal', False))
    view = live_view.start(run.dir, fol, bot, truth=a.truth, window=not a.no_view)
    t0 = time.time()
    try:
        bot.ready()
        input('robot next to the start wall on its LEFT, L2 toe ~25 mm away. Enter to start: ')
        if toe_model and cal:
            print('Measuring residual gyro drift for 30 s. Keep the robot still.')
            rate, frame0 = bot.measure_yaw_drift()
            run.add_config(yaw_reference=dict(rate_dpm=rate, frame0=frame0))
        run.ev('start')
        fol.run()
    except x9_loop.ProbeRecoveryStop as e:
        print(f'Wall tracking stopped: {e}. See the lap_stop event in the run log.')
    except (TimeoutError, RuntimeError, ConnectionError) as e:
        print(f'\n{e}')
        if isinstance(e, NoMotion):
            print('STOPPED: the robot does not move when told to (WiFi / battery?). Check it, then start a new run '
                  'from where it stands; python3 -m utils.stitch <this run> <next run> joins the two logs.')
        run.ev('error', msg=str(e), kind=type(e).__name__, tb=traceback.format_exc())
    except KeyboardInterrupt:
        print()
        run.ev('stopped_by_user')
    finally:
        if view is not None:
            view.stop()
        m = fol.map_json()
        run.save_json('frontend_map.json', m)
        run.save_csv('corners.csv', fol.corners)
        run.save_csv('steps.csv', fol.steps)
        rows = fol.scale_rows()
        run.save_csv('wall_scales.csv', rows)
        run.add_config(duration_s=round(time.time() - t0), closed=fol.closed, kind=fol.kind,
                       corners=len(fol.corners), lost_replies=bot.lost_replies,
                       sender_errors=bot.sender_errors, sender_restarts=bot.sender_restarts,
                       send_errors=getattr(link, 'send_errors', None))
        try:
            x9_loop.report(m)
        except Exception as e:
            print(f'map report failed: {e}')
        if rows:
            print('\ncorner calibration per wall (s = real / commanded, forward):')
            for r in rows:
                f = lambda v: '   -  ' if v is None else f'{v:.3f}'
                print(f"  wall {r['wall']:2d}: start(rear) {f(r['s_start'])}  end(front) {f(r['s_end'])}"
                      f"  -> {f(r['s_wall'])} ({r['from_']})")
        try:
            bot.close()
        except SystemExit:
            pass
        run.close()
        print(f'\nraw data -> {run.dir}/')
    if not a.no_backend:
        from utils import backend
        try:
            backend.report(run.dir, truth=a.truth or None)
        except Exception as e:
            print(f'back end failed ({e}); run it later: python3 -m utils.backend {run.dir}')
            traceback.print_exc()
    return run.dir
