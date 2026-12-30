"""X8: follow an L-shaped wall (one concave + one convex corner), wall on the LEFT (stage 8).

Run from code/, robot on the floor, WiFi joined, robot parallel to the wall, L2 toe ~25 mm away:
    python3 x8_follow.py                       # 50 mm steps, stop after 3 corners or 80 steps
    python3 x8_follow.py --corners 1

Each step (the robot stands still for every probe):
  1. A/P (wall_angle) only at the start, after each corner, or when the side gaps show a trend
     (--trend mm per mm walked, twice in a row, same sign): turn parallel, remember that yaw as
     wall_yaw; every walk/strafe then holds wall_yaw on the gyro (2026-11-28, Sean: the IMU keeps
     the heading, A/P every 3 steps was slow and misfired near the wall end).
  2. probe F (leg L1 forward, every step: it only sees ~60 mm ahead): wall ahead  -> CONCAVE corner:
        back up until the front wall is >= --turn-room from the body centre (the toes sweep a
        260 mm circle while turning), turn -90 on the gyro, wall_angle on the new wall,
        corner = turned + residual  (~ -90 for a square corner)
  3. probe L (every --side-every steps): no wall on the left        -> CONVEX corner:
        walk --clear forward (the body passes the wall end), turn +90, strafe left in --seek
        steps until probe L touches, wall_angle, corner = turned + residual (~ +90)
  4. otherwise walk --step forward.

Lateral control (--ctrl, 2026-11-29):
  ekf (default)  one filter for the side gap AND the slip: state [gap g, slip n to steer against];
                 every walk predicts g += D * tan(n - phi), every side probe corrects both. Each walk
                 steers phi = n + atan(KP * (g - --gap) / --step) (PI: n is the integral part).
                 A side gap far ABOVE the prediction (innovation > --gate sigma) = the wall ENDED;
                 an ordinary large gap is not (X8: all 5 false wall ends were +32..44 mm with an
                 expected gap that had already drifted out). Strafing only when g leaves 8..55 mm.
  old            X8: walk with drift_deg (adapted by check_trend), strafe back (keep_gap) when the
                 gap leaves 15..40 mm, a gap jump > JUMP_GAP = wall end.
Walk distances use the floor-slope scale (utils/robot.py odo_scale()); --odo fixed = ODO_SCALE.
Prints one line per step; corners -> logs/x8_<date>_<time>.csv (one row per corner), and
every step -> logs/x8steps_<date>_<time>.csv.
"""
import argparse
import csv
import math
import os
import time

from utils.corner_cal import body_u
from utils.esp_link import add_link_args, open_link
from utils.motion_model import sim_move, sim_table
from utils.contact_geometry import CONTACT_SIGMA, TOE_L1
from utils.robot import DRIFT_DEG, FAST_V, SWEEP_X0, Robot, ext_for

TOE_RADIUS = 260.0      # body centre -> any toe while standing (mm): the circle the toes sweep when turning
L1_X = 225.5            # L1 toe ahead of the body centre (mm)
L1_Y = 130.2            # L1 toe left of the body centre (mm)
# front probe (L1 forward), X8a 2026-11-27: ext = 1.0 * gap + 27 (gap 0..60 mm, residual std 5 mm);
# a wall 88 mm ahead was out of reach. So a front miss only says "nothing within ~60 mm":
# never walk further than FRONT_SAFE between two front probes, or L1 walks into the wall.
FRONT_SLOPE, FRONT_OFFSET = 1.0, 27.0
FRONT_SAFE = 50.0
FRONT_MAX = 80.0        # front probe reach (ext): sees a wall up to ~53 mm ahead > one step. Saves ~1 s per miss
FRONT_V = 40.0          # mm/s all the way out (where the front wall is is never known in advance); 30 -> 40 (firmware max)
FRONT_LIFT = 30.0       # mm: front probes lift only this much (was 50): -0.8 s per probe
# Side G (Dec 13, needs the Dec 13 firmware): L1 goes G_FWD straight forward (like F), then left, on one
# path; ext = path length. A contact past the bend (ext > G_FWD) is a wall AHEAD-LEFT: a shallow concave
# corner (Dec 12 field H->I, 22 deg), which a straight F probe never touches (run 184006). Geometry:
# /mnt/project-files/dec12-experiment/sim/probe_geometry/final.py.
G_FWD = 75.0            # mm forward before the bend (the same forward reach as F at FRONT_MAX 80)
G_FWD2 = 45.0           # mm: the second, shorter-bend probe that gives a second point on an ahead-left wall
G_REPEAT_TOL_MM = 22.0   # planar distance between repeated commanded toe contacts
G_MAX = 135.0           # mm: path length cap (firmware PROBE_G_MAX); fwd 75 -> 60 mm left
G_LEFT_OFFSET = 13.0    # mm the toe moves on after meeting a wall before the contact is confirmed (front line b)
SIDE_MARGIN = 15.0      # side probes go fast until this far short of the ext the last gap predicts
CLOSE_GAP = 45.0        # mm: a probe that touched at <= this gap proves the body is near the wall, so a
                        # neighbouring miss means the wall ENDED, not drift (X8 run 5: strafing in to
                        # "confirm" a real wall end pushed the body 80 mm sideways and spoiled the corner)
STRAFE_GAIN = 0.75      # strafe this share of the gap error per try (Dec 13 fix 7: 0.7 -> 0.75)
STRAFE_MAX = 40.0       # mm, largest single sideways correction
STRAFE_MIN = 12.0       # mm, smallest one: run 183719 (STRAFE_SCALE_L 0.6) sent 8-16 mm strafes 6 times and
                        # the gap never moved (37-40 mm): too short to get through a gait cycle. Dec 13 fix 7: 20 -> 12,
                        # since STRAFE_SCALE_L/_R now turn 12 mm into 13-16 mm commanded; a fixed 20 ping-ponged
                        # (lap 2 at H: gap 7.6 -> -20 -> 36.9 -> +20 -> 18.9)
DRIFT_GAIN = 0.6        # adapt walk's slip compensation by this share of the slip measured between side probes
                        # 0.3 -> 0.6 (2026-11-28): at the X8 start the robot slides out 9-27 deg (open floor 1-3),
                        # it must catch up within 1-2 side probes
DRIFT_RANGE = (6.0, 30.0)   # X8 run 161113: gain 0.5 and 0..25 let it fall to 1.8 deg, then it slid right
                            # max 20 -> 30 (2026-11-28, runs 211643/214703 needed ~25-30)
                            # ~10 deg on the next wall (the slip is not the same on every heading)
JUMP_GAP = 30.0        # mm: a side gap that GROWS by more than this since the last one is not trusted
                        # (X8 run 161113: 39.6 -> 81.3 at ext 92.8 = L2's toe brushing past the wall END)
FAR_GAP = 60.0          # mm: a side miss after a gap above this may just be drift (one strafe to check);
                        # at or below it the wall has ENDED (X8 run 161113: strafing in 4 + 2 times after a
                        # real wall end is what this replaces)
SWEEP_REACH_PAST = 25.0 # sweep: L2 goes this far PAST the old wall line (last gap + this), 30..70 mm
SWEEP_GAP_MIN = 30.0    # mm: closer to the wall than this -> strafe out before sweeping. Dec 13 exp5: the robot
                        # drifted to a 3-15 mm gap and the upper leg hit the wall while L2 swung out to the left
EDGE_CAL_N = 2          # Dec 13: at a wall end, this many sweep calibrations of the wall's walk scale:
EDGE_P1 = (-12.0, 18.0)  # sweep past accepted as the start of a measured step (a --step walk then ends <= ~85)
EDGE_P1_AIM = 3.0       # aim for this past when backing up
EDGE_BACK_RATIO = 1.7   # first guess, commanded / achieved backward mm (lap 3: backward s ~0.6 vs forward ~1.1)
EDGE_BACK_MAX = 160.0   # mm commanded per back-up move
EDGE_BACK_TRIES = 4
EDGE_BACK_TOTAL = 250.0   # mm commanded: never back up further than this in one edge calibration
EDGE_WIN = (-15.0, 100.0)  # sweep past window in which the step's end (p2) is believed
SWEEP_NONE_PAST = 100.0 # sweep touched nothing: assume the end is as far back as the last side hit allows
# --ctrl ekf (2026-11-29, x9prep: replay on the 8 X8 runs + Monte Carlo, /mnt stage8/x9prep)
EKF_R = 2.8                 # side-probe gap noise, mm (X5)
EKF_SIG_STEP = 8.0          # random slip per ~54 mm walked, deg (X8: walls B-D 8 +- 6 deg)
EKF_Q_N = 3.0               # how fast the needed slip compensation may change, deg per ~54 mm walked.
                            # 2 -> 3 (2026-11-29, run 151706): on wall B the needed slip fell 26 -> 7 deg over
                            # 50 cm and n_hat lagged (gap 37 -> 4.5 mm). Not 4: replay of the X8 logs puts a real
                            # wall end at d = 2.19 with 4 (2.49 with 3, 2.79 with 2) against EKF_GATE 2.7
EKF_N0, EKF_SIG_N0 = DRIFT_DEG, 15.0   # each NEW wall starts from this slip guess (wall A needed ~32,
                            # B-D ~8: carrying it over corners gave false alarms in the replay)
EKF_KP = 0.5                # share of the gap error steered out over one step
EKF_PHI = (-10.0, 45.0)     # steering range, deg (+ = left, toward the wall)
EKF_GATE = 2.7              # wall end: gap above the prediction by more than this many sigma.
                            # Replay: 5 false ends <= 0.76, 2 real ends 2.96 / 3.38, others <= 1.77
EKF_BAND = (8.0, 55.0)      # strafe (one keep_gap try) only outside this gap band, mm
EKF_FAST_ERR = 15.0         # side probe every step while |g - --gap| is larger than this


class GapEKF:
    """Extended Kalman filter for wall following. State x = [g, n]:
      g = side gap (mm, L2 toe to the wall), n = slip angle walk() must steer against to go straight
      along the wall (deg; + = the robot slides right, away from the wall).
    The kinematic model uses g += D * tan(n - phi). With a motion table, n is the
    residual rightward rotation of the table prediction. Both models let n drift slowly.
    Measurement: a side probe gives g directly (noise EKF_R)."""

    def __init__(self, g, n0=EKF_N0, sig_n0=EKF_SIG_N0, motion_table=None, gap_sigma=EKF_R):
        self.motion_table = motion_table
        self.gap_var = gap_sigma ** 2
        self.x = [float(g), float(n0)]
        self.P = [[self.gap_var, 0.0], [0.0, sig_n0 ** 2]]

    @property
    def g(self):
        return self.x[0]

    @property
    def n(self):
        return self.x[1]

    @property
    def sig_g(self):
        return math.sqrt(self.P[0][0])

    @property
    def sig_n(self):
        return math.sqrt(self.P[1][1])

    def reset_gap(self, g):
        """After a strafe the gap is re-measured, the slip estimate stays."""
        self.x[0] = float(g)
        self.P = [[self.gap_var, 0.0], [0.0, self.P[1][1]]]

    def predict(self, D, phi, odometry=None):
        if D <= 0:
            return
        if self.motion_table is None or odometry is None:
            u = math.radians(self.n - phi)
            delta = D * math.tan(u)
            b = D * math.radians(1.0) / math.cos(u) ** 2
            q_g = (54.0 * math.tan(math.radians(EKF_SIG_STEP))) ** 2 * D / 54.0
        else:
            mean, cov = sim_move(self.motion_table, *odometry, action='walk')
            # n is the residual rightward rotation after the table's mean.
            # The wall is on the left, so positive left displacement reduces the gap.
            s, c = math.sin(math.radians(self.n)), math.cos(math.radians(self.n))
            delta = s * mean[0] - c * mean[1]
            b = math.radians(1.0) * (c * mean[0] + s * mean[1])
            q_g = s * s * cov[0, 0] - 2 * s * c * cov[0, 1] + c * c * cov[1, 1]
        self.x[0] += delta
        (p00, p01), (p10, p11) = self.P
        q_n = EKF_Q_N ** 2 * D / 54.0
        # P = F P F' + Q with F = [[1, b], [0, 1]]
        self.P = [[p00 + b * (p01 + p10) + b * b * p11 + q_g, p01 + b * p11],
                  [p10 + b * p11, p11 + q_n]]

    def innovation(self, z):
        """(r, S): measured - predicted gap and its variance."""
        return z - self.x[0], self.P[0][0] + self.gap_var

    def update(self, z):
        r, S = self.innovation(z)
        k0, k1 = self.P[0][0] / S, self.P[1][0] / S
        self.x = [self.x[0] + k0 * r, self.x[1] + k1 * r]
        (p00, p01), (p10, p11) = self.P
        self.P = [[(1 - k0) * p00, (1 - k0) * p01], [p10 - k1 * p00, p11 - k1 * p01]]

    def steering_neutral(self, step):
        """Steering expected to hold the current gap."""
        return self.n if self.motion_table is None else self.command(self.g, step)

    def command(self, target, step):
        """Steering for the next walk: slip estimate + proportional pull toward target."""
        if self.motion_table is None:
            phi = self.n + math.degrees(math.atan(EKF_KP * (self.g - target) / step))
            return min(EKF_PHI[1], max(EKF_PHI[0], phi))

        # Invert the table's lateral response over the steering range. The walk
        # command bounds total displacement, so bx and by are its projections.
        desired = EKF_KP * (self.g - target)
        low, high = EKF_PHI
        s, c = math.sin(math.radians(self.n)), math.cos(math.radians(self.n))
        for _ in range(14):
            phi = (low + high) / 2
            p = math.radians(phi)
            mean, _ = sim_move(self.motion_table, step * math.cos(p), step * math.sin(p), action='walk')
            left = -s * mean[0] + c * mean[1]
            if left < desired:
                low = phi
            else:
                high = phi
        # Return the exact endpoint on saturation, as used by the heading check.
        phi = (low + high) / 2
        if phi < EKF_PHI[0] + 0.01:
            return EKF_PHI[0]
        if phi > EKF_PHI[1] - 0.01:
            return EKF_PHI[1]
        return phi


def front_gap(ext):
    return (ext - FRONT_OFFSET) / FRONT_SLOPE


class Follower:
    # A contact controller can request a fresh measurement before a scheduled walk.
    side_witness_needed = False
    front_check_needed = False

    def __init__(self, bot, a):
        self.bot, self.a = bot, a
        self.toe_contacts = getattr(bot, 'probe_model', 'legacy') == 'toe'
        self.gap_sigma = CONTACT_SIGMA if self.toe_contacts else EKF_R
        self.k = 0
        self.dist = 0.0            # real mm walked along the current wall
        self.steps, self.corners = [], []
        self.last_gap = None       # last side gap (mm): lets the next side probe go out fast
        self.prev_gap = None       # the side gap before that (to judge a side miss)
        self.wall_yaw = None       # imu_yaw parallel to the current wall (set by an A/P alignment)
        self.need_align = True     # A/P at the start
        self.trend_ref = None      # (along, gap) of the last side probe with no strafe since
        self.trend = []            # gap change per mm walked between such probes
        self.motion_table = (sim_table(a.gait) if getattr(a, 'gap_model', 'kinematic') == 'sim' else None)
        self.ekf = None            # --ctrl ekf: GapEKF of the current wall (None = no gap known yet)
        self.measured_gap = None  # direct feedback mode: last side reading on this wall
        self.new_wall = True       # the next ekf_start() is on a new wall: start n from EKF_N0
        self.edge_cal_n = getattr(a, 'edge_cal', 0) or 0   # Dec 13: sweep calibrations at wall ends

    def log(self, **kw):
        kw.update(step=self.k, yaw=round(self.bot.yaw(), 1), along=round(self.dist), t=time.strftime('%H:%M:%S'))
        self.steps.append(kw)
        print('  ' + '  '.join(f'{k}={v}' for k, v in kw.items() if k not in ('t',)))

    def walk(self, dist):
        return self.bot.walk(dist, heading=self.wall_yaw)

    def strafe(self, dist):
        self.trend_ref, self.trend = None, []   # a strafe changes the gap: start the trend again
        return self.bot.strafe(dist, heading=self.wall_yaw)

    def check_trend(self, gap):
        """Side gap trend with the heading held: two rates in a row beyond --trend, same sign ->
        the heading is probably off -> A/P again. (The slip left after DRIFT_DEG is ~0.06.)"""
        if self.trend_ref is not None and self.dist - self.trend_ref[0] > 20:
            rate = (gap - self.trend_ref[1]) / (self.dist - self.trend_ref[0])
            # heading is held on the gyro, so a gap change while walking straight is slip: + = away
            # from the wall (right) -> steer more left. Adapt half of it each time (2026-11-28).
            slip = math.degrees(math.atan(rate))
            old = self.bot.drift_deg
            self.bot.drift_deg = min(DRIFT_RANGE[1], max(DRIFT_RANGE[0], old + DRIFT_GAIN * slip))
            self.log(ev='drift', rate=round(rate, 3), slip=round(slip, 1),
                     drift_deg=round(self.bot.drift_deg, 1))
            self.trend = (self.trend + [rate])[-2:]
            if len(self.trend) == 2 and all(abs(r) > self.a.trend for r in self.trend) \
                    and self.trend[0] * self.trend[1] > 0:
                self.log(ev='trend', rate=round(rate, 2))
                self.need_align = True
        self.trend_ref = (self.dist, gap)

    def front_distance(self, contact):
        if self.toe_contacts:
            return contact['contact_point'][0] - TOE_L1[0]
        return front_gap(contact['ext'])

    def front(self):
        """Front probe, confirmed. X8 run 5: a front probe with nothing ahead 'touched' (rise 152, 171 mA
        on the last 2 frames, threshold 150): single-frame noise reaches ~220 mA in this run, while a
        real front contact only rises ~170-220 mA, so a higher threshold would also lose real walls.
        Instead a hit is accepted only if a second, all-slow probe also touches by first ext + 15 mm."""
        side = getattr(self.a, 'front_probe', 'F')
        if side == 'G':
            return self.front_g()
        f = self.bot.probe('F', max_mm=FRONT_MAX, lift_mm=FRONT_LIFT, v_fast=FRONT_V, slow_from=FRONT_MAX)
        if not f['contact']:
            return f
        g = self.bot.probe('F', max_mm=min(95.0, f['ext'] + 15), lift_mm=FRONT_LIFT)
        if g['contact']:                   # max_mm = first ext + 15: the wall is where it was
            return g
        self.log(ev='front_false', ext=f['ext'])
        return dict(f, contact=False)

    def _confirm_g_contact(self, first, fwd):
        """Accept a slow G hit only when another hit supports the same contact."""
        hits = [first]
        for _ in range(2):
            limit = min(G_MAX, max(hit['ext'] for hit in hits) + 15.0)
            repeat = self.bot.probe('G', max_mm=limit, lift_mm=FRONT_LIFT, reach=fwd)
            if not repeat['contact']:
                return repeat
            repeat_left = repeat['ext'] > fwd + 1.0
            for hit in hits:
                hit_left = hit['ext'] > fwd + 1.0
                separation = math.dist(hit['contact_point'][:2], repeat['contact_point'][:2])
                if hit_left == repeat_left and separation <= G_REPEAT_TOL_MM:
                    return repeat
            self.log(ev='probe_conflict', side='G', reach=fwd, ext_first=first['ext'],
                     ext_repeat=repeat['ext'],
                     distance=round(math.dist(hits[-1]['contact_point'][:2], repeat['contact_point'][:2]), 1))
            hits.append(repeat)
        return dict(repeat, contact=False)

    def front_g(self, fwd=G_FWD):
        """Probe forward and then left. Confirm the hit before classifying its path segment."""
        first = self.bot.probe('G', max_mm=G_MAX, lift_mm=FRONT_LIFT, v_fast=FRONT_V,
                               slow_from=G_MAX, reach=fwd)
        if not first['contact']:
            return dict(first, left=False)
        if self.toe_contacts:
            f = self._confirm_g_contact(first, fwd)
        else:
            f = self.bot.probe('G', max_mm=min(G_MAX, first['ext'] + 15), lift_mm=FRONT_LIFT, reach=fwd)
        if not f['contact']:
            self.log(ev='front_false', ext=first['ext'])
            return dict(f if self.toe_contacts else first, contact=False, left=False)
        if f['ext'] <= fwd + 1.0:
            return dict(f, left=False)
        if self.toe_contacts:
            bx, by, _ = f['contact_point']
        else:
            bx, by = L1_X + fwd, L1_Y + max(0.0, f['ext'] - fwd - G_LEFT_OFFSET)
        return dict(f, left=True, bx=bx, by=by)

    def side(self, max_mm=None):
        """Side probe, fast until SIDE_MARGIN short of where the last gap says the wall is."""
        kw = {}
        if self.last_gap is not None:
            expected = self.last_gap if self.toe_contacts else ext_for(self.last_gap)
            kw = dict(v_fast=FAST_V, slow_from=expected - SIDE_MARGIN)
        if max_mm is not None:
            kw = dict(max_mm=max_mm)  # slow throughout the bounded measurement
        r = self.bot.probe('L', **kw)
        self.prev_gap = self.last_gap
        self.last_gap = r['gap'] if r['contact'] else None
        return r

    def tracking_side(self):
        return self.side()

    def ekf_start(self, gap):
        """--ctrl ekf: a freshly measured gap (after an align, a corner or a strafe). On a new wall the
        filter starts again (slip guess EKF_N0), on the same wall only the gap is reset."""
        if self.a.ctrl == 'direct':
            self.measured_gap = gap
            self.new_wall = False
            return
        if self.a.ctrl != 'ekf' or gap is None:
            return
        if self.ekf is None or self.new_wall:
            self.ekf = GapEKF(gap, motion_table=self.motion_table,
                              gap_sigma=self.gap_sigma)
            self.new_wall = False
        else:
            self.ekf.reset_gap(gap)
        self.bot.drift_deg = self.ekf.steering_neutral(self.a.step)

    def new_heading(self):
        """--ctrl ekf, after a corner turn: the slip learned on the old wall does not carry over
        (X8: wall A ~32 deg, B-D ~8), so the walks up to the new wall's filter steer with EKF_N0."""
        if self.a.ctrl == 'ekf':
            self.bot.drift_deg = EKF_N0

    def keep_gap(self, gap, tries=3):
        g = self._keep_gap(gap, tries)
        self.ekf_start(g)
        return g

    def _keep_gap(self, gap, tries=3):
        """Closed loop: strafe toward --gap and probe again, up to 3 times (X8 run 1: one open-loop
        strafe of 39 mm only closed ~12 mm). gap = the last measured gap. Returns the new gap or None."""
        # X8 run 2: full corrections overshot both ways (into the wall / out of reach), so move only
        # STRAFE_GAIN of the error, at most STRAFE_MAX mm, and treat a miss as "about 70 mm".
        for _ in range(tries):
            if gap is None:
                return None                # the wall is gone: never keep strafing into nothing
            err = gap - self.a.gap
            if abs(err) <= self.a.gap_tol:
                return gap
            if err < 0 and gap >= self.a.gap - 10:
                return gap                 # a bit close is fine: any right move overshoots 20-45 mm
            move = math.copysign(min(max(abs(err) * STRAFE_GAIN, STRAFE_MIN), STRAFE_MAX), err)
            self.strafe(move)
            self.last_gap = gap - move      # where the wall should be now (for the fast probe)
            r = self.side()
            gap = r['gap'] if r['contact'] else None
            self.log(ev='gap', move=round(move), gap=round(gap, 1) if gap is not None else None)
        return gap

    def wall_ended(self, last):
        """Probe L missed; last = the gap the previous side probe gave (None if unknown).
        At most ONE strafe, never a search: X8 run 161113 strafed left 4 + 2 times after the wall
        had really ended. True = the wall ended (convex corner)."""
        if last is not None and last <= FAR_GAP:
            return True                    # the wall was right there a step ago: it ended
        move = min(STRAFE_MAX * 1.5, (last if last is not None else FAR_GAP) - self.a.gap)
        self.strafe(move)                  # far before the miss: maybe drift, look once closer in
        self.last_gap = (last - move) if last is not None else None
        r = self.side()
        self.log(ev='side_check', move=round(move), gap=round(r['gap'], 1) if r['contact'] else None)
        if not r['contact']:
            return True
        return self.keep_gap(r['gap']) is None

    def walk_watching(self, dist):
        """Walk dist in FRONT_SAFE pieces with a front probe before each (never blind).
        Returns (walked, front_gap or None)."""
        done = 0.0
        while done < dist - 1:
            f = self.front()
            if f['contact']:
                return done, self.front_distance(f)
            step = self.walk(min(FRONT_SAFE, dist - done))
            if step < 1.0:
                break
            done += step
        return done, None

    def ap_lost(self):
        """A/P missed during re-alignment. Like side_lost(): strafe toward the wall and try
        the A/P alignment again, twice. Returns None if the wall came back (aligned), else the
        extra mm to walk before the convex turn: A (60 mm ahead of L2) missing means the wall end
        may be up to PROBE_DX ahead of L2, further than for a plain side miss (X8 run 4)."""
        a_hit, p_hit = self.bot.last_ap
        gap_a, gap_p = self.bot.last_ap_gaps
        self.log(ev='ap_miss', a=int(a_hit), p=int(p_hit), gap=round(gap_p, 1) if gap_p is not None else None)
        if p_hit and not a_hit and gap_p <= CLOSE_GAP:
            self.prev_gap = gap_p          # for the sweep's reach
            return 60.0                    # P (60 mm behind L2) touched close by, A did not: the wall
                                           # ends between them -> corner right here, no strafing
        if not a_hit and not p_hit and self.last_gap is not None and self.last_gap <= CLOSE_GAP:
            return 0.0                     # close a moment ago, nothing now on either side: ended behind
        for _ in range(1):                 # otherwise it may be drift: strafe in and look again (once)
            self.strafe(self.a.seek)
            self.last_gap = None
            if self.align() is not None:
                self.log(ev='ap_found')
                return None
        a_hit, p_hit = self.bot.last_ap
        self.strafe(-self.a.seek)
        return 60.0 if (p_hit and not a_hit) else 0.0

    def align(self):
        """Turn parallel to the left wall, then strafe to --gap. Returns the residual deg or None."""
        w = self.bot.wall_angle(self.last_gap)
        if w is None:
            return None
        turned = 0.0
        if abs(w['deg']) > 2.0:
            turned = self.bot.turn(w['deg'])
        self.wall_yaw = self.bot.yaw() + (w['deg'] - turned)   # parallel: what is left of the turn
        self.need_align = False
        if turned == 0.0:                 # no turn: the A/P gaps already give it, skip a probe
            gap = (w['gap_a'] + w['gap_p']) / 2
        else:                             # a turn shifts the body sideways (X6/X8): measure again
            r = self.side()
            gap = r['gap'] if r['contact'] else None
        self.log(ev='align', angle=round(w['deg'], 1), turned=round(turned, 1),
                 gap=round(gap, 1) if gap is not None else None)
        g = self.keep_gap(gap)
        if g is not None:
            # 2026-11-28: without this the first walks after an align never adapted drift_deg
            # (the slip is measured from the last side probe with no strafe since)
            self.trend_ref = (self.dist, g)
        return w['deg'] - turned

    def settle_on_new_wall(self, kind, turned, yaw_before):
        """After a corner turn: wall_angle on the new wall -> corner angle."""
        w = self.bot.wall_angle(self.last_gap)
        if w is None:
            print('  no wall after the corner turn: stopping')
            return False
        extra = self.bot.turn(w['deg']) if abs(w['deg']) > 2.0 else 0.0
        self.wall_yaw = self.bot.yaw() + (w['deg'] - extra)
        self.need_align = False
        self.trend_ref, self.trend = None, []
        self.new_wall = True                # --ctrl ekf: slip starts from EKF_N0 again
        corner = turned + w['deg']          # heading change from parallel-to-old to parallel-to-new
        self.corners.append(dict(n=len(self.corners) + 1, kind=kind, corner_deg=round(corner, 1),
                                 gyro_turn=round(turned, 1), residual=round(w['deg'], 1),
                                 gyro_total=round(self.bot.yaw() - yaw_before, 1),
                                 along=round(self.dist), t=time.strftime('%H:%M:%S')))
        print(f'  ==> {kind.upper()} corner: {corner:+.1f} deg (gyro {turned:+.1f}, residual {w["deg"]:+.1f})'
              f' after {self.dist:.0f} mm of wall')
        self.dist = 0.0
        r = self.side()
        self.keep_gap(r['gap'] if r['contact'] else (w['gap_a'] + w['gap_p']) / 2)
        return True

    def concave(self, fgap):
        y0 = self.bot.yaw()
        front = L1_X + fgap                                  # body centre -> front wall
        back = self.a.turn_room - front
        if back > 0:
            self.walk(-back)
        turned = self.bot.turn(-90)
        self.wall_yaw = None                                 # hold whatever the turn gave until A/P
        self.new_heading()
        return self.settle_on_new_wall('concave', turned, y0)

    def find_end(self):
        """X8 sweep (Sean, 2026-11-28): L2 reaches past the old wall line and sweeps backward to
        touch the wall's END face -> how far the body centre is already past the end. Replaces
        the fixed --clear walk, which overshot by the 0..100 mm the body had already passed.
        Returns past (mm), or None if the wall has not ended after all."""
        gap = self.prev_gap if self.prev_gap is not None else self.a.gap
        if gap < SWEEP_GAP_MIN:                  # exp5: too close -> the femur touches the end face first
            self.strafe(-(SWEEP_GAP_MIN - gap))
            self.prev_gap = gap = SWEEP_GAP_MIN
            self.log(ev='sweep_strafe_out', gap=round(gap, 1))
        retried = False
        self._end_point = None
        self._end_confirmed = False              # Dec 18: the sweep touched the end face (x9 convex uses it)
        for k in range(3):
            sw = self._sweep()
            if sw['state'] == 'end':
                past = max(sw['past'], -SWEEP_X0)
                self._end_confirmed = True
                self._end_point = sw.get('r', {}).get('contact_point')
                return self.edge_cal(past) if self.edge_cal_n > 0 else past
            if sw['state'] == 'none':
                # Dec 13: the side probe runs every 2nd walk, so the end can be up to ~140 mm back while
                # the sweep reaches ~110: back up one walk and sweep again before guessing
                if not retried:
                    retried = True
                    self.dist -= abs(self.walk(-self.a.step))
                    sw = self._sweep()
                    if sw['state'] == 'end':
                        past = max(sw['past'], -SWEEP_X0)
                        self._end_confirmed = True
                        self._end_point = sw.get('r', {}).get('contact_point')
                        return self.edge_cal(past) if self.edge_cal_n > 0 else past
                # the last side probe <= 100 mm back still touched, so the end cannot be further
                # back than that: if the sweep found nothing, under-walk rather than overshoot
                return SWEEP_NONE_PAST
            # 'wall': touched while going out at x = +20 -> the wall goes on at least that far
            if k < 2:
                walked, fg = self.walk_watching(40)
                self.dist += walked
                if fg is not None:
                    return None
        return None

    def _sweep(self):
        gap = self.prev_gap if self.prev_gap is not None else self.a.gap
        reach = min(70.0, max(30.0, gap + SWEEP_REACH_PAST))
        sw = self.bot.sweep(reach)
        self.log(ev='sweep', state=sw['state'], reach=round(reach),
                 past=round(sw['past'], 1) if sw['past'] is not None else None)
        return sw

    def _odo(self):
        f = self.bot._frame()
        return f['odo_x'], f['odo_y'], f['odo_yaw']

    def edge_cal(self, past):
        """Dec 13: walk scale of the wall just ended, with its END as the ruler (sweep, ~2 mm repeatable).
        Each round: back up (closed loop on the sweep) until the end is just ahead of L2's sweep start
        (p1 in EDGE_P1), then ONE --step walk forward (the same call as along the wall), sweep (p2):
        s = (p2 - p1) / forward odometry. Lap 3: a one-shot back-off of past + 45 mm (forward scale) fell
        short (backward s ~0.6), so the 2nd forward walk ran out of the window. EDGE_CAL_N rounds.
        Returns the last measured past."""
        est = []
        ratio = EDGE_BACK_RATIO                 # commanded / achieved backward mm (learned on the way)
        past0, backed, back_real = past, 0.0, 0.0               # Dec 14 sim: 'none' after an 'end' kept backing up 650 mm
        for k in range(self.edge_cal_n):
            p1 = None
            for t in range(EDGE_BACK_TRIES):
                if EDGE_P1[0] <= past <= EDGE_P1[1]:
                    p1 = past
                    break
                want = past - EDGE_P1_AIM       # + = back up
                if want > 0:
                    req = min(EDGE_BACK_MAX, want * ratio, max(0.0, EDGE_BACK_TOTAL - backed))
                    if req < 5.0:
                        break                   # backed up as far as allowed
                    got_b = abs(self.walk(-req))
                    self.dist -= got_b
                    backed += req
                    back_real += req / ratio    # in forward-walk mm (ratio = commanded / achieved)
                else:                           # backed too far (end ahead of the window): forward a bit
                    req = -min(40.0, -want)
                    self.dist += self.walk(-req)
                    backed += req
                    back_real += req
                sw = self._sweep()
                if sw['state'] == 'end':
                    got = past - sw['past']
                    if req > 0 and got > 5:
                        ratio = min(3.0, max(0.8, req / got))
                    past = max(sw['past'], -SWEEP_X0)
                elif sw['state'] == 'wall':     # the end is more than ~20 mm ahead: walk on to it
                    past = -SWEEP_X0 - 15.0
                else:                           # nothing: the wall is out of reach sideways, not behind:
                    # backing up more cannot find it. Walk back to where the calibration started.
                    self.log(ev='edge_cal_lost', round=k + 1, why='none', backed=round(backed, 1))
                    if back_real > 5.0:
                        self.dist += self.walk(back_real)
                    return past0
            if p1 is None and EDGE_P1[0] <= past <= EDGE_P1[1]:
                p1 = past
            if p1 is None:
                self.log(ev='edge_cal_lost', round=k + 1, past=round(past, 1), why='back')
                break
            o1 = self._odo()
            self.dist += self.walk(self.a.step)
            o2 = self._odo()
            sw = self._sweep()
            if sw['state'] != 'end':
                self.log(ev='edge_cal_lost', round=k + 1, state=sw['state'], why='step')
                past = SWEEP_NONE_PAST if sw['state'] == 'none' else p1
                break
            past = max(sw['past'], -SWEEP_X0)
            ux, uy = body_u(o1, o2)
            if ux > 15 and EDGE_WIN[0] <= sw['past'] <= EDGE_WIN[1]:
                s = (sw['past'] - p1) / ux
                est.append(round(s, 4))
                self.log(ev='edge_cal', round=k + 1, p1=round(p1, 1), p2=round(sw['past'], 1),
                         ux=round(ux, 1), uy=round(uy, 1), s=round(s, 4), ratio=round(ratio, 2))
            else:
                self.log(ev='edge_cal_lost', round=k + 1, p2=round(sw['past'], 1), ux=round(ux, 1), why='window')
        if est:
            self.log(ev='edge_cal_result', s=est, n=len(est))
            print('  ==> edge calibration (wall end as a ruler): s = ' + ' '.join(f'{v:.3f}' for v in est))
        return past

    def convex(self, extra=0.0):
        """Wall ended on the left. Geometry (wall end = corner C, old wall gap g ~ 25 mm):
          0. sweep (find_end): past = how far the body centre already is beyond C;
          1. walk TOE_RADIUS + gap - past, so the centre is 260 + 25 mm beyond C: after the left
             turn the end face (the new wall) is then 25 mm from L2's toe;
          2. turn +90. Now the new wall starts AHEAD of the body: the centre was 260 + g ~ 285 mm
             from the old wall line, which is where the new wall begins. So:
          3. walk --enter (default 380 = 285 + PROBE_DX 60 + 35) so that L2 and the P probe are
             both beside the new wall, front-probing as usual;
          4. strafe left until probe L touches, then align (A/P) -> corner angle.
        Returns False to stop, True to go on (also when the wall turned out not to end)."""
        y0 = self.bot.yaw()
        past = self.find_end()
        if past is None:
            self.log(ev='no_end')
            print('  the wall goes on (sweep touched it): back to following')
            self.need_align = True
            return True
        go = max(0.0, TOE_RADIUS + self.a.gap - past)
        walked, fg = self.walk_watching(go)
        self.log(ev='clear', past=round(past, 1), go=round(go), walked=round(walked))
        if fg is not None:
            # X8 run 5 turned this into a concave corner (turned RIGHT): wrong. The wall on the left
            # has ended, so something ahead is a separate obstacle: no room for the convex turn.
            self.log(ev='front_during_clear', walked=round(walked), gap=round(fg, 1))
            print(f'  obstacle {fg:.0f} mm ahead while passing the wall end: not enough room for the convex turn, stopping')
            return False
        turned = self.bot.turn(90)
        self.wall_yaw = None
        self.new_heading()
        walked, fg = self.walk_watching(self.a.enter)
        self.log(ev='enter', walked=round(walked), front=round(fg, 1) if fg is not None else None)
        if fg is not None:
            print('  wall ahead right after the convex turn: stopping (corridor too narrow?)')
            return False
        moved = 0.0
        while moved < self.a.seek_max:
            r = self.side()
            if r['contact']:
                break
            moved += self.strafe(self.a.seek)
        else:
            print('  no wall found after the convex turn: stopping')
            return False
        self.log(ev='seek', moved=round(moved))
        return self.settle_on_new_wall('convex', turned, y0)

    def shallow_signal(self, r, z):
        return False

    def direct_step(self):
        """Proportional steering from measured side gap with no prediction or slip state."""
        if self.new_wall:
            self.measured_gap = None
        previous = self.measured_gap
        if previous is None or self.k % self.a.side_every == 0:
            side = self.side()
            if not side['contact']:
                self.log(ev='side_miss', prev=previous)
                self.measured_gap = None
                return self.wall_ended(previous)
            gap = side['gap']
            if previous is not None:
                if self.shallow_signal(gap - previous, gap):
                    return 'shallow'
                if gap - previous > JUMP_GAP:
                    self.log(ev='side_jump', gap=round(gap, 1), prev=round(previous, 1))
                    self.measured_gap = None
                    return self.wall_ended(previous)
            self.measured_gap = gap
            self.new_wall = False
            self.log(ev='direct_gap', gap=round(gap, 1))
            if not EKF_BAND[0] <= gap <= EKF_BAND[1]:
                self.measured_gap = self.keep_gap(gap, tries=1)
                if self.measured_gap is None:
                    return True
        if self.front_check_needed:
            return False          # a lateral recovery changed the pose; check the front again
        phi = math.degrees(math.atan(EKF_KP * (self.measured_gap - self.a.gap) / self.a.step))
        phi = min(EKF_PHI[1], max(EKF_PHI[0], phi))
        self.bot.drift_deg = phi
        walked = self.walk(self.a.step)
        self.bot.drift_deg = 0.0
        self.dist += walked
        self.log(ev='walk', walked=round(walked), phi=round(phi, 1), g=round(self.measured_gap, 1))
        return False

    def increasing_gap(self, observed, predicted):
        return self.wall_ended(predicted)

    def hold_far_gap(self, observed):
        return False

    def ekf_step(self):
        """--ctrl ekf, one step after the front probe: side probe (every --side-every steps, or every
        step while the gap estimate is off), filter update / wall-end test, then walk one step with
        the filter's steering. True = the wall ended (convex corner)."""
        e = self.ekf
        target = self.a.gap
        step = self.a.step
        recheck_side = False
        if (self.side_witness_needed or e is None or self.k % self.a.side_every == 0
                or (not getattr(self.a, 'fixed_side_rate', False) and abs(e.g - target) > EKF_FAST_ERR)):
            if e is not None:
                self.last_gap = e.g                # the fast part of the probe goes to the prediction
            s = self.tracking_side()
            if 'step_limit_mm' in s:
                step = min(step, s['step_limit_mm'])
                recheck_side = True
            if e is None or s.get('after_strafe') or s.get('side_witness'):
                # At startup and reacquisition, initialize the gap from this
                # contact. Its innovation against the pre-correction pose is stale.
                if not s['contact']:
                    self.log(ev='side_miss', prev=None)
                    return self.wall_ended(None)
                self.ekf_start(s['gap'])
                e = self.ekf
            elif not s['contact']:
                self.log(ev='side_miss', pred=round(e.g, 1))
                return self.wall_ended(e.g)        # predicted <= FAR_GAP -> ended, else one strafe check
            else:
                z = s['gap']
                r, S = e.innovation(z)
                d = r / math.sqrt(S)
                if self.shallow_signal(r, z):      # x9: the wall closing in = maybe a shallow corner
                    return 'shallow'
                if d > self.a.gate:                # far more outward than slip can explain: the wall end
                    self.log(ev='ekf_end', gap=round(z, 1), pred=round(e.g, 1), d=round(d, 2))
                    self.last_gap = None
                    return self.increasing_gap(z, e.g)
                e.update(z)
                self.log(ev='ekf', gap=round(z, 1), r=round(r, 1), d=round(d, 2), g=round(e.g, 1),
                         n=round(e.n, 1), sig_n=round(e.sig_n, 1))
                if not EKF_BAND[0] <= z <= EKF_BAND[1]:      # far off: one strafe, then measure again
                    observed = self.keep_gap(z, tries=1)
                    if observed is None:
                        return True                # strafed in and the wall was gone
                    if self.hold_far_gap(observed):
                        return False
                    e = self.ekf
        if self.front_check_needed or self.side_witness_needed:
            return False
        phi = e.command(target, step)
        self.bot.drift_deg = phi
        walked = self.walk(step)
        if recheck_side:
            self.side_witness_needed = True
        self.bot.drift_deg = e.steering_neutral(self.a.step)
        odometry = getattr(self.bot, 'last_walk_odo', None) if e.motion_table is not None else None
        e.predict(walked, phi, odometry)
        self.dist += walked
        self.log(ev='walk', walked=round(walked), phi=round(phi, 1), g=round(e.g, 1), n=round(e.n, 1),
                 scale=round(self.bot.last_scale, 3),
                 slope=round(self.bot.last_slope, 2) if self.bot.last_slope is not None else None)
        return False

    def run(self):
        while self.k < self.a.max_steps and len(self.corners) < self.a.corners:
            self.k += 1
            if self.need_align:
                if self.align() is None:
                    if self.k == 1:
                        print('  A/P found no wall at the start: place L2 ~25 mm from the wall')
                        return
                    extra = self.ap_lost()
                    if extra is not None:          # the wall really ended: convex corner
                        if not self.convex(extra):
                            return
                        continue
            f = self.front()
            if f['contact']:
                g = self.front_distance(f)
                self.log(ev='front', ext=f['ext'], gap=round(g, 1))
                if not self.concave(g):
                    return
                continue
            if self.a.ctrl == 'ekf':
                if self.ekf_step():
                    if not self.convex():
                        return
                continue
            gap = None
            far = self.last_gap is not None and self.last_gap > self.a.gap + 10
            if self.k % self.a.side_every == 0 or far:      # every step while the gap is above 35 mm
                s = self.side()
                ended = False
                jump = (s['contact'] and self.prev_gap is not None
                        and s['gap'] - self.prev_gap > JUMP_GAP)
                if jump:                    # Sean 2026-11-28: a big jump outward = brushing the wall end
                    self.log(ev='side_jump', gap=round(s['gap'], 1), prev=round(self.prev_gap, 1))
                    self.last_gap = None
                if not s['contact'] or jump:
                    self.log(ev='side_miss', prev=round(self.prev_gap, 1) if self.prev_gap is not None else None)
                    ended = self.wall_ended(self.prev_gap)
                else:
                    gap = round(s['gap'], 1)
                    self.check_trend(gap)           # slip since the last side probe -> adapt drift_deg
                    if gap > self.a.gap + 15 or gap < self.a.gap - 10:     # outside 15..40 mm (was 10..45)
                        # drifting out: pull in; too close: push out. A miss after pulling in = the wall ended
                        g = self.keep_gap(gap)
                        ended = g is None
                        if g is not None:
                            self.trend_ref = (self.dist, g)   # measure the next slip from here
                if ended:
                    if not self.convex():
                        return
                    continue
            walked = self.walk(self.a.step)
            self.dist += walked
            self.log(ev='walk', gap=gap, walked=round(walked), scale=round(self.bot.last_scale, 3),
                     slope=round(self.bot.last_slope, 2) if self.bot.last_slope is not None else None)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--step', type=float, default=FRONT_SAFE, help=f'mm walked between front probes (<= {FRONT_SAFE:.0f})')
    ap.add_argument('--side-every', type=int, default=2, help='side probe every N steps (2 x 50 mm = a 10 cm grid)')
    ap.add_argument('--gap', type=float, default=25, help='wall gap to keep (mm, L2 toe to wall)')
    ap.add_argument('--trend', type=float, default=0.15, help='A/P again when the side gap changes by more than this per mm walked, twice in a row')
    ap.add_argument('--gap-tol', type=float, default=10, help='strafe back when the gap is off by more than this (mm)')
    ap.add_argument('--turn-room', type=float, default=TOE_RADIUS + 30, help='mm from body centre to the front wall before a concave turn')
    ap.add_argument('--enter', type=float, default=380, help='mm walked after the convex turn before looking for the new wall')
    ap.add_argument('--seek', type=float, default=40, help='mm per sideways step when looking for the wall after a convex turn')
    ap.add_argument('--seek-max', type=float, default=250, help='give up after this much sideways seeking (mm)')
    ap.add_argument('--corners', type=int, default=3, help='stop after this many corners')
    ap.add_argument('--max-steps', type=int, default=80)
    ap.add_argument('--ctrl', choices=['ekf', 'old'], default='ekf',
                    help='lateral control: ekf = merged gap + slip filter (2026-11-29), old = X8 keep_gap + check_trend')
    ap.add_argument('--gate', type=float, default=EKF_GATE, help='ekf: wall end when the gap is this many sigma above the prediction')
    ap.add_argument('--odo', choices=['slope', 'fixed'], default='fixed', help='walk scale: floor slope (default) or ODO_SCALE')
    add_link_args(ap)
    a = ap.parse_args()
    if a.step > FRONT_SAFE:
        ap.error(f'--step {a.step:.0f} > {FRONT_SAFE:.0f}: the front probe only sees ~60 mm ahead')

    bot = Robot(open_link(a))
    bot.odo_mode = a.odo
    print(f'frames -> {bot.log_path}   (ctrl {a.ctrl}, odo {a.odo})')
    os.makedirs('logs', exist_ok=True)
    stamp = time.strftime('%Y%m%d_%H%M%S')
    fol = Follower(bot, a)
    try:
        bot.ready()
        input('robot parallel to the wall on its LEFT, L2 toe ~25 mm away. Enter to start: ')
        fol.run()
    except (TimeoutError, RuntimeError) as e:
        print(f'\n{e}')
    except KeyboardInterrupt:
        print()
    finally:
        for name, rows in ((f'x8_{stamp}.csv', fol.corners), (f'x8steps_{stamp}.csv', fol.steps)):
            if rows:
                keys = []
                for r in rows:
                    keys += [k for k in r if k not in keys]
                with open(os.path.join('logs', name), 'w', newline='') as fh:
                    w = csv.DictWriter(fh, fieldnames=keys)
                    w.writeheader()
                    w.writerows(rows)
                print(f'{len(rows)} rows -> logs/{name}')
        try:
            bot.close()
        except SystemExit:
            pass


if __name__ == '__main__':
    main()
