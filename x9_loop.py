"""X9: follow a CLOSED wall loop once around (wall on the LEFT), notice the loop has closed,
say room or island, and correct the map with the closure (stage 8).

Run from code/, robot on the floor next to the start wall, WiFi joined:
    python3 x9_loop.py                         # one lap, wall heights on, ekf control
    python3 x9_loop.py --no-height             # skip the wall-height probes (~20 s per wall)
    python3 x9_close.py logs/x9map_<stamp>.json --truth x9_course.json --png map.png   # vs the tape

Wall following, probes and the lateral control are X8's (x8_follow.Follower, --ctrl ekf). New here:
  * corners need not be 90 deg (Sean 2026-11-29: 38 / 63 / 72 / 96 deg corners). A corner turns a
    coarse 90 deg, then settle(): A/P; if A or P misses, the angle comes from L + the probe that
    touched (60 mm apart instead of 120) and the robot turns by it; if that misses too, turn
    AP_STEP toward the side that touched and try again (A missing = nose away from the wall =
    turn left). Corner angle = wall_yaw(new) - wall_yaw(old), whatever turns it took.
  * after a convex turn: walk ENTER_BLIND, then side-probe every step until L2 touches the new wall
    (X9 sim: slip during the clear walk put the new wall up to ~100 mm off the fixed 380 mm enter).
    X9 run 2026-11-29 (C -> D): the clear walk aims CLEAR_SHORT short; once L2 is ENTER_PAST beside
    the new wall by dead reckoning and L still misses, strafe toward it (<= ENTER_STRAFE, then walk
    on); L touching far out (> --gap + FAR_GAP) strafes in first; no extra walk after L touches:
    settle uses L + A, and refine_angle() redoes the angle with A/P one step later.
  * a probe whose result line is lost over WiFi is sent again (Robot.probe, PROBE_RETRIES).
  * a wall ahead while entering after a convex turn (a short wall, X9 wall D = 38 cm) is the next
    CONCAVE corner, not a stop: settle on the short wall first, then the main loop turns.
  * map: dead reckoning (walks / strafes along the gyro heading) and every probe contact as a wall
    point; walls = gyro direction + points; corners = intersections of consecutive wall lines.
    Walls are straight, so once a wall's line is known each side contact moves the pose ACROSS onto
    it (slip never piles up); a new wall's line comes from the front / sweep contact made before
    the turn, so the turn's sideways shift is measured (turn_shift_seen) instead of assumed.
  * loop closure (checked at every corner): sum of turns within LOOP_TOL of +-360, the corner has the
    same type as corner 1 and its angle within MATCH_DEG, and it lies within
    max(CLOSE_MIN, CLOSE_FRAC * walked perimeter) of corner 1 -> settle on the next wall (= wall 1
    again) and stop. Sum -360 (right turns) = ROOM, +360 = ISLAND.
  * wall height once per wall (X7 Robot.wall_height) after the corner (--no-height to skip).
Writes logs/x9map_<stamp>.json (walls, points, corners, heights, closure), logs/x9_<stamp>.csv
(one row per corner), logs/x9steps_<stamp>.csv (every step), and prints the corrected map.
"""
import argparse
import csv
import json
import math
from contextlib import contextmanager
import os
import time

import x8_follow as x8
from utils.esp_link import add_link_args, open_link
from utils.motion_model import sim_move
from utils.wall_winding import WallWinding
from utils.contact_geometry import CONTACT_SIGMA, TOE_L2
from utils.robot import PROBE_DX, SWEEP_X0, Robot
from utils.side_witness import S_REACH_MAX, S_SWEEP_MIN, IncompleteSideWitness, acquire_side_line, observe_known_side
import x9_close

SIDE_Y = 260.4          # mm: a side gap g means the wall is SIDE_Y + g left of the body centre (X5 line:
                        # ext = 0.89 g + 20 from L2's standing toe at y = 237.9)
L1_Y = 130.2            # mm: L1's toe (the front probe) is this far left of the centre
AP_STEP = 25.0          # deg: extra turn when A/P and the L fallback both miss
AP_TRIES = 4
SIDE_CONFIRM_MARGIN = 2.0  # mm beyond the tracking band for firmware contact debounce at 20 mm/s
SIDE_PROGRESS_MM = 2.0     # two consecutive verified changes below this gain indicate a stall
LP_DX = PROBE_DX        # L (x = 0) and A or P (x = +-60) are this far apart
LOOP_TOL = 45.0         # deg: |sum of turns| within 360 +- this counts as one full turn
ENTER_BLIND = 230.0     # mm walked after a convex turn before side-probing for the new wall (it starts ~285 ahead)
ENTER_PAST = 100.0      # mm: by dead reckoning L2 is this far beside the new wall -> strafe toward it. Not
                        # less: the clear walk also drifts AWAY from the old wall (X9 sim 58 mm, video
                        # 40 mm), so the new wall starts that much further ahead, and strafing before
                        # it starts drives L2's leg into the corner (X9 sim n1, wall I)
SEEK_FACE_MAX = 600.0   # mm: seek_by_turn() walks at most this far toward the new wall
ENTER_STRAFE = 120.0    # mm: strafe at most this far in before walking on again (then alternate)
CLEAR_SHORT = 0.0       # mm: aim the clear walk this much short. 40 tried 2026-11-29: run 17:39 the clear
                        # walk slipped 1.3x (D out of reach), run 20:14 it walked 0.7x and with 40 short
                        # L2 ended 2.5 cm inside the next wall's line and stuck on the H/I box corner. The
                        # clear walk is +-30 %, so aim at the middle of the window: L2's toe (238 mm)
                        # + 5 cm .. L's reach (~340 mm) -> the nominal 285 mm
REFINE_MAX = 8.0        # deg: an A/P refine further than this from the L + A angle is ignored
FAR_GAP = 30.0          # mm: L touched the new wall this much beyond --gap -> strafe in before walking on
SHIFT_MAX = 60.0        # mm: a turn shift across the new wall larger than this = wrong contact, ignored
MATCH_DEG = 20.0        # deg: the closing corner's angle must match corner 1's within this
# Dec 12 exp4 run 162420 (failed at E -> F): checks on A/P readings and on the EKF's slip estimate
AP_TOUCH = 0.0          # mm: an A/P gap at or below this = a toe started on / against the wall, the reading is
                        # clipped (C -> D read 1.0 deg with gaps -9 / -12 mm and D came out ~7 deg off):
                        # strafe AP_BACKOFF away and measure again (at most twice)
AP_BACKOFF = 25.0       # mm
AP_FAR_OK = 65.0        # mm: ... unless the other gap would then be out of reach (> this): a big real angle
                        # (nose far out), keep the reading (the angle checks below still apply)
AP_TRUST = 20.0         # deg: a settle A/P bigger than this is not turned on alone: concave -> turn by it and
                        # confirm (the next A/P must be <= AP_CONFIRM), else walk AP_VERIFY_WALK and measure again
AP_CONVEX_MAX = 15.0    # deg: after a CONVEX turn the gyro already turned ~90 and the robot stands at the new
                        # wall's start, so a bigger residual means P (60 mm behind L2) is still past the corner
                        # (D -> E read -33.3 deg, A 1.8 / P 79.8 mm, the robot turned and walked E 22 deg off):
                        # walk AP_VERIFY_WALK along the wall and measure again
AP_VERIFY_WALK = 100.0  # mm
AP_CONFIRM = 8.0        # deg
CORNER_RANGE = (12.0, 125.0)   # deg: |corner| outside this (gyro turn + A/P) is not a believable corner
BATT_WARN_V = 6.3        # Dec 13: standing bus voltage (2S Li-ion): warn once ...
BATT_STOP_V = 6.0        # ... and stop the run cleanly after 3 passes below this (lap 2 run 2 died at 5.7-5.8 V)
NO_PROGRESS_N = 10       # Dec 13: passes of run() in a row ...
NO_PROGRESS_MM = 30.0    # ... that walked less than this in total and found no corner -> stop
                               # (low end 25 -> 12 on Dec 13: the Dec 12 field's H->I corner is 22 deg)
EKF_N_CHECK = 25.0      # deg: slip estimate above this (walls are 7-14, X8 wall A 32) or the steering stuck at
EKF_SAT_WALKS = 2       # its limit for this many walks -> stop and A/P: a heading error looks like slip to the
                        # EKF (wall E: n 39-45, phi 45 on 9 of 10 walks, gap held, nothing noticed)
# Concave corners (Dec 13, after run 184006): turned in steps of at most TURN_STEP with an A/P after each,
# stopping once parallel to the new wall, instead of a coarse -90 first (22 deg H->I would be over-turned 68).
TURN_STEP = 30.0        # deg per step
TURN_MAX = 135.0        # deg: give up stepping (fall back to the settle search) past this much
TURN_CONFIRM_DIR = 3.0  # deg: two A/P before / after a step agree on the wall direction
CONVEX_DEV = 10.0       # deg: a convex settle that moves the wall direction this far from the gyro's turn needs a 2nd reading
CONVEX_AP_TRIES = 5     # Dec 15 lap 10: convex settle rounds (strafe / one step), heading never changed by L + A/P
CLEAR_FRONT_MIN = 25.0  # mm: a wall ahead after a confirmed wall end: back off to this front gap before the convex turn
TURN_SEEK_FROM = 50.0   # deg turned: from here an A/P double miss -> strafe toward the new wall (not more turn)
TURN_SEEK_MAX = 120.0   # mm
TOE_TURN_SEEK_FROM = 80.0  # deg of right turn before a double miss can justify a sideways search
TOE_TURN_SEEK_STEP = 30.0  # mm, one bounded search after the coarse turn
TURN_LINE_FAR = 50.0      # mm: both A/P contacts leave clearance for one small lateral recheck
TURN_LINE_SEEK = 20.0     # mm
CONVEX_SETTLE_DEV = 5.0 # deg: convex settle: A/P may move the wall direction this far from the gyro's 90 (else gap only)
CONVEX_WALK_MAX = 100.0 # mm: at most this much walking in the convex settle (P not yet beside a short new wall)
CONVEX_TOUCH = 8.0      # mm: an A/P/L gap at or below this after a convex turn = toe against the wall -> back off
NEW_WALL_SEEK = 150.0   # mm: an L miss this soon after a corner is the robot off the wall, not the wall's end
CONVEX_AGREE = 4.0      # deg: ... and the 2nd reading must give the same wall direction (else the gyro turn is kept)
TURN_NEAR = 8.0         # mm: an A/P toe this close to the wall during a stepped turn -> back off first
TURN_BACKOFF_MAX = 75.0 # mm: at most this much backing off per turn
TURN_ITERS = 11       # Dec 14: +2 for the turn back to the best reading
TURN_LINE_CORNER = 60.0  # deg: the L check (A and P on one wall) only for corners under this
TURN_OK = 4.0           # deg: the stepped turn stops when the A/P is this close to parallel ...
TURN_LINE = 6.0         # mm: ... and an L probe (x = 0) lies on the A-P line within this: A and P on ONE wall.
TURN_REPEAT_L_TOL = 2 * math.sqrt(1.5) * CONTACT_SIGMA  # 2 nominal SDs of L - (A + P)/2
                        # Sim Dec 13: after the first 30 deg step at a 45 deg corner A touched the new wall and
                        # P the old one, reading -7 deg (looked parallel) -> corner 36 instead of 45.
TURN_MIXED_STEP = 10.0  # deg further right when A and P were on two walls (still under-turned)

SHALLOW_TURN_MAX = 60.0 # deg: a shallow corner's stepped turn gives up past this
# Shallow concave corners: the L-path front probe (side G) touches a wall ahead-LEFT. A second G probe
# with the bend G_FWD2 (30 mm further back) gives a second point; the two give the new wall's direction.
SHALLOW_MIN, SHALLOW_MAX = 8.0, 70.0   # deg: a believable two-point angle; else one TURN_STEP and A/P
G_BEND_AHEAD = 8.0      # mm: a G contact at most this far past the bend = a wall straight ahead (Dec 13 sim F->G: 76.7)
SHALLOW_CHECK_AHEAD = 20.0  # deg: a two-point angle steeper than this -> look straight ahead (F) before turning
SHALLOW_STEEP = 35.0    # deg: a two-point angle steeper than this is a normal corner (45/64/90): ignore the
                        # ahead-left contacts on this wall and walk on to the straight-ahead contact, which
                        # keeps the front-leg corner calibration (the Dec 12 field's 45 deg corners)
SHALLOW_WALK = 100.0    # mm walked along the new heading before the settle A/P, so P is past the corner
SHALLOW_SINGLE_START = 16.0 # deg when a second G contact is unavailable
SHALLOW_VERIFY_STEP = 30.0   # mm to recheck the candidate line from another body position
SHALLOW_AGREE_DEG = 14.0     # coarse G line vs settled A/P heading
SHALLOW_LINE_MM = 45.0       # allow for turn translation and command-model error when comparing contact sets
SHALLOW_RETRY_PASSES = 2     # allow another observation on the old wall before retrying a rejected candidate
# Second corner signal: a side gap far INSIDE the EKF prediction (the wall closing in, ~0.4 mm per mm
# walked at a 22 deg corner) when the G probe missed it (nose 8 deg away from the wall: worst case)
SHALLOW_R = -15.0       # mm innovation (sim: -12 fired on plain walls)
SHALLOW_SIDE_MIN = 10.0 # deg: the L + A angle must close in at least this much
TURN_RECOVERY_TRIES = 2   # bounded repositioning before declaring the new wall unconfirmed
TURN_RECOVERY_DIST = 45.0 # mm, reverse the already traversed approach
HEADING_CORNER_DEG = 12.0  # a large durable heading change requires a separate wall hypothesis
EKF_CHECK_OK = 10.0     # deg: a check that found the heading right lets the slip grow this much more first
CLOSE_MIN, CLOSE_FRAC = 400.0, 0.15   # mm: the closing corner must be this near corner 1 (dead reckoning)
# Dec 15 (laps 4 + 7): the gyro heading drifts against the walls, +0.7 / +1.2 deg/min (the wall direction
# imu_yaw + A/P angle rises on every wall). Every A/P within DRIFT_AP_MAX of parallel gives one
# reading of its wall's direction; a least-squares fit (one constant per wall + one shared rate) gives
# the drift rate, used for the loop-closure heading. (Correcting each corner angle with it helped
# lap 7, turn rms 7.6 -> 5.1, but hurt lap 4, 3.8 -> 7.5: the in-wall heading checks already fold part of
# the drift into corner_deg, so the corner angles are left alone.)
DRIFT_AP_MAX = 20.0     # deg: A/P angles beyond this (mid-turn readings) are not used
DRIFT_MIN_WALLS = 2     # walls with >= 2 readings needed before the rate is used
DRIFT_MAX = 3.0         # deg/min: a fitted rate beyond this is not trusted
LOOP_GYRO_TOL = 45.0    # deg: drift-corrected heading change since wall 1 within 360 +- this = one turn
CLOSE_FRAC_GYRO = 0.30  # closing corner within this fraction of the perimeter, when the gyro test passed


class ProbeRecoveryStop(Exception):
    """The controller exhausted the measured clearance for a lateral approach."""

class LoopFollower(x8.Follower):
    short_probes = False
    _front_guard = None
    _right_block = None
    _front_chord = None

    def __init__(self, bot, a):
        super().__init__(bot, a)
        self.short_probes = getattr(a, 'short_probes', False)
        self.pose = [0.0, 0.0]           # dead-reckoned body centre, mm, gyro frame
        self.walls = []                  # dict(yaw, pts, height, ...) of every wall followed
        self.pending = []                # contacts that belong to the NEXT wall (front / sweep)
        self.closed = False
        self.kind = None
        self._mark = None
        self.last_w = None               # the last A/P that was used (for the heading check)
        self._heading_check = False
        self._sat = 0
        self._n_check = EKF_N_CHECK
        self._shallow = False            # the corner being settled was found as a shallow one (no calibration)
        self._ignore_left = False        # this wall's ahead-left wall is a steep corner: wait for a straight hit
        self._shallow_retry_at = 0
        self._turn_retries = 0
        self._recovery_count = 0
        self._recovered_at = -1
        self._drift_wall = None
        self._wall_rates = {}
        self._straight_chain = WallWinding(PROBE_DX)
        self._inline_drift_probe = False
        self._side_witness_active = False
        if self.toe_contacts:
            original_probe = bot.probe
            def observed_probe(side='L', *args, **kwargs):
                hit = original_probe(side, *args, **kwargs)
                # On an abort the firmware can echo the REQUESTED limit in ext.
                # Leave the raw event in RunLog, but never interpret it as free space.
                if self.short_probes and (hit.get('by') == 'aborted'
                                          or (not hit['contact'] and hit.get('by') == '')):
                    self._stop_probe_recovery('probe_interrupted', side=side,
                                              probe_frame=hit.get('probe_frame'))
                if not self._side_witness_active:
                    frame = bot.link.frame
                    if (getattr(bot, 'yaw_reference_frame', None) is not None
                            and frame and frame.get('imu_yaw') is not None):
                        frame = dict(frame, imu_yaw=bot.frame_heading(frame))
                    self._straight_chain.observe(self._wid, side, hit, frame, self._inline_drift_probe)
                return hit
            bot.probe = observed_probe
        self._first_return_heading = None
        self._n_walls = []               # Dec 15: slip learned on each finished wall (slip_prior)
        self._wid = 0                    # wall index, +1 at every mark() (= the run log's wall)
        self._apy = []                   # (t min, wall index, wall direction in the gyro frame) per A/P
        orig = bot.wall_angle

        def wall_angle(*args, **kw):             # every A/P that worked -> two wall points
            for k in range(3):
                w = orig(*args, **kw)
                if w is None:
                    return None
                if kw.get('max_mm') is None and min(w['gap_a'], w['gap_p']) <= AP_TOUCH and k < 2 \
                        and max(w['gap_a'], w['gap_p']) + AP_BACKOFF <= AP_FAR_OK:
                    self.log(ev='ap_reject', why='touching', angle=round(w['deg'], 1),
                             gap_a=round(w['gap_a'], 1), gap_p=round(w['gap_p'], 1))
                    self.strafe(-AP_BACKOFF)     # right, away from the wall, and measure again
                    continue
                break
            if self.walls:
                self.ap_points(w)
            if abs(w['deg']) <= DRIFT_AP_MAX:
                self._apy.append((self._tmin(), self._wid, self.bot.yaw() + w['deg']))
            self.last_w = w
            return w
        bot.wall_angle = wall_angle

    # ---------- dead reckoning + wall points ----------
    def _heading(self):
        return self.wall_yaw if self.wall_yaw is not None else self.bot.yaw()

    def _body_to_world(self, bx, by, yaw=None):
        yaw = self.bot.yaw() if yaw is None else yaw
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        return (self.pose[0] + c * bx - s * by, self.pose[1] + s * bx + c * by)

    def _advance_pose(self, action, command, heading, nominal):
        # The recorded command remains available to the gap EKF and back end.
        # All translation of the online pose uses the same body-frame mean.
        yaw = heading
        bx, by = nominal
        if self.motion_table is not None:
            if command is None and math.hypot(*nominal) > 0:
                raise RuntimeError('translation has no body-frame command odometry')
            if command is not None:
                (bx, by), _ = sim_move(self.motion_table, *command, action=action)
                if self.bot.last_translation_yaw is not None and math.isfinite(self.bot.last_translation_yaw):
                    yaw = self.bot.last_translation_yaw
        c, s = x9_close.unit(yaw)
        self.pose[0] += float(c * bx - s * by)
        self.pose[1] += float(s * bx + c * by)
        c, s = x9_close.unit(yaw - heading)
        return float(c * bx - s * by), float(s * bx + c * by)

    def walk(self, dist):
        if dist:
            self._verified_side = None
        guard = self._front_guard
        if dist > 0 and guard and guard['wall'] == self._wid:
            # Keep sampling both feet at short intervals while traversing the
            # previous front-probe range. Even a false negative cannot release
            # an entire normal step at the previously reported obstruction.
            dist = min(dist, guard['limit'])
            self.log(ev='front_guard_step', command_mm=round(dist, 1))
            guard['travel'] += dist
            if guard['travel'] >= x8.FRONT_MAX:
                self._front_guard = None
        heading = self._heading()
        walked = super().walk(dist)
        action = 'walk' if dist >= 0 else 'back'
        along, _ = self._advance_pose(action, getattr(self.bot, 'last_walk_odo', None),
                                      heading, (math.copysign(abs(walked), dist), 0.0))
        return max(0.0, along if dist >= 0 else -along)

    def strafe(self, dist):
        if dist:
            self._verified_side = None
        heading = self._heading()
        moved = super().strafe(dist)
        if self.paired_front:
            self.front_check_needed = True
        _, across = self._advance_pose('strafe', getattr(self.bot, 'last_strafe_odo', None),
                                       heading, (0.0, moved))
        return across

    @staticmethod
    def _normal(w):
        return -math.sin(math.radians(w['yaw'])), math.cos(math.radians(w['yaw']))

    @property
    def side_toe_y(self):
        return TOE_L2[1] if self.toe_contacts else SIDE_Y

    def _point(self, bx, gap, kind, wall=None):
        """A contact `gap` mm out from body x = bx -> wall point. On a wall whose line is known
        (yaw + offset), the walls are straight: the contact says where the BODY is across the wall,
        so the dead-reckoned pose is moved across onto it (lateral drift / slip never piles up)."""
        w = wall if wall is not None else self.cur
        p = self._body_to_world(bx, self.side_toe_y + gap)
        if self._mark is None and w.get('off') is not None:
            nx, ny = self._normal(w)
            e = nx * p[0] + ny * p[1] - w['off']
            self.pose[0] -= e * nx
            self.pose[1] -= e * ny
            p = (p[0] - e * nx, p[1] - e * ny)
        w['pts'].append((round(p[0], 1), round(p[1], 1), kind))

    def set_line(self, w, src):
        """Fix wall w's line offset from the points src (its direction is w['yaw'])."""
        nx, ny = self._normal(w)
        w['off'] = sum(nx * x + ny * y for x, y, *_ in src) / len(src)

    @property
    def cur(self):
        return self.walls[-1]

    def new_wall_record(self):
        self._recovery_count = 0
        self._recovered_gap = None
        self.side_witness_needed = False
        self._side_seek_along = None
        self._verified_side = None
        self._standoff_used = False
        self._standoff_remaining = PROBE_DX
        self._small_heading_checks = []
        self._span_used = self._span_verify = self._span_corrected = False
        self.walls.append(dict(n=len(self.walls), yaw=None, pts=[point[:3] for point in self.pending], height=None,
                               pose_start=[round(v) for v in self.pose]))
        self.pending = []

    def side(self, max_mm=None):
        r = super().side(max_mm)
        if r['contact'] and self.walls:
            self._point(0.0, r['gap'], 'L')
        return r

    def discard_interrupted_trial(self):
        """Discard uncommitted observations, keeping every actual motion."""
        if getattr(self, '_mark', None) is None:
            return {}
        stage = getattr(self, '_heading_stage', None)
        if stage is None:
            self.cancel_turn()
            self.wall_yaw = self.cur['yaw']
            return {}
        angle_count, direction_count, frame = stage
        self._take_settle_points()
        del self._apy[angle_count:]
        directions = self._straight_chain.readings.get(self._wid, [])
        del directions[direction_count:]
        self._straight_chain.stroke.clear()
        self._heading_stage = None
        return {'discard_heading_after_frame': frame} if frame is not None else {}

    def _stop_probe_recovery(self, reason, **details):
        details.update(self.discard_interrupted_trial())
        self.log(ev='lap_stop', reason=reason, **details)
        raise ProbeRecoveryStop(reason)

    @contextmanager
    def control_side_probes(self):
        previous = getattr(self, '_side_witness_active', False)
        self._straight_chain.stroke.clear()
        self._side_witness_active = True
        try:
            yield
        finally:
            self._side_witness_active = previous

    def side_span(self, *, starting=False, middle_missed=False):
        # Auxiliary toe locations guide the controller. They do not become a
        # fictitious contact at x=0 or provide a new corner observation.
        if not self.short_probes or not getattr(self, 'toe_contacts', False) or not self.paired_front:
            return None
        heading = getattr(self, 'wall_yaw', None)
        if not starting and (heading is None or getattr(self, '_mark', None) is not None):
            return None
        limit = self.a.gap + self.a.gap_tol + CONTACT_SIGMA
        self.front_check_needed = True
        with self.control_side_probes():
            try:
                if starting:
                    face = acquire_side_line(self.bot, limit, angle_limit=AP_TRUST, yaw_tolerance=TURN_CONFIRM_DIR,
                                             line_tolerance=TURN_LINE, middle_missed=middle_missed)
                else:
                    face = observe_known_side(self.bot, heading, limit, heading_tolerance=AP_CONFIRM,
                                              yaw_tolerance=TURN_CONFIRM_DIR)
            except IncompleteSideWitness as error:
                self._stop_probe_recovery('side_witness_incomplete', detail=str(error))
        if (face is None or not x8.EKF_BAND[0] <= face['gap'] <= S_REACH_MAX
                or min(gap for _, gap in face['points']) <= TURN_NEAR):
            return None
        self.log(ev='side_span', starting=starting, gap_mm=round(face['gap'], 1),
                 angle_deg=round(face['angle'], 1), points=face['points'])
        return face

    def verify_miss(self, reading, reach):
        ext = reading.get('ext')
        if (getattr(self, 'toe_contacts', False) and not reading['contact']
                and (reading.get('by') != 'max_reach' or ext is None
                     or not math.isfinite(ext) or abs(ext - reach) > 0.41)):
            self._stop_probe_recovery('side_probe_incomplete', requested_mm=reach,
                                      reported_mm=reading.get('ext'), outcome=reading.get('by'))

    def _place_middle_along_edge(self):
        """A newly confirmed convex face can begin between L and the forward A stroke."""
        ahead = self.bot.probe('A')
        if not ahead['contact'] or ahead['gap'] <= CONVEX_TOUCH:
            return None
        # The ahead toe is one probe baseline forward of L. Reposition once,
        # checking both fronts, then require an actual L at the new pose.
        before = len(self.pending)
        walked, blocked = self.walk_watching(min(PROBE_DX, self.a.step, x8.FRONT_SAFE))
        self.dist += walked
        del self.pending[before:]
        self.log(ev='convex_edge_place', ahead_mm=round(ahead['gap'], 1), walked=round(walked, 1),
                 front_blocked=blocked is not None)
        return self.side(max_mm=95.0) if blocked is None and walked > 1.0 else None

    def _check_standoff(self, gap):
        """Queue one guarded step on a reachable straight face after inward shuffling stalled."""
        if (not getattr(self, '_following_step', False) or self._verified_side is not None
                or self._standoff_remaining < 1
                or not self.paired_front or self._mark is not None or self.need_align
                or self.wall_yaw is None or not self._side_needs_approach(gap)
                or gap > 95.0 - 2 * CONTACT_SIGMA):
            return None
        yaw = self.bot.yaw()
        relative = x9_close.wrap(self.wall_yaw - yaw)
        if abs(relative) > AP_TRUST:
            return None
        # Cap both strokes to the observed face plus its measurement uncertainty.
        # A fresh anterior hit checks that the face continues ahead of L.
        dy = PROBE_DX * math.tan(math.radians(relative))
        limit = min(95, math.ceil(gap + max(0.0, dy) + CONTACT_SIGMA + SIDE_CONFIRM_MARGIN))
        with self.control_side_probes():
            a = self.bot.probe('A', max_mm=limit)
            ahead = PROBE_DX
            if not a['contact'] and self._recovery_count >= 2:
                self.verify_miss(a, limit)
                # On a finite straight face A can be past the edge while the
                # first part of S still reaches it 20 mm ahead of L.
                ahead = SWEEP_X0
                dy = ahead * math.tan(math.radians(relative))
                reach = min(S_REACH_MAX, math.ceil(gap + max(0, dy) + CONTACT_SIGMA + SIDE_CONFIRM_MARGIN))
                short = self.bot.probe('S', max_mm=S_SWEEP_MIN, reach=reach)
                if not short['contact']:
                    self.verify_miss(short, S_SWEEP_MIN)
                    return None
                pt = short.get('contact_point')
                if (short.get('by') != 'reach' or pt is None or abs(pt[0] - ahead) > 0.5
                        or not 0 < pt[1] - TOE_L2[1] <= reach + 0.5):
                    return None
                a = dict(contact=True, by='current', gap=pt[1] - TOE_L2[1])
            if not a['contact'] or a.get('by') != 'current' or abs(x9_close.wrap(self.bot.yaw() - yaw)) > TURN_OK:
                return None
            l = self.bot.probe('L', max_mm=math.ceil(gap + CONTACT_SIGMA + SIDE_CONFIRM_MARGIN))
        if not l['contact'] or l.get('by') != 'current' or abs(x9_close.wrap(self.bot.yaw() - yaw)) > TURN_OK:
            return None
        ahead_gap = a['gap'] - dy
        # Successive contact strokes can physically displace the chassis away
        # from the wall. Accept that sequence only when both increments are
        # outward and individually resolved within the sensor uncertainty.
        recoil = (self._standoff_used and 0 <= ahead_gap - gap <= CONTACT_SIGMA
                  and 0 <= l['gap'] - ahead_gap <= CONTACT_SIGMA / 2)
        if (min(l['gap'], a['gap']) <= TURN_NEAR or abs(ahead_gap - l['gap']) > CONTACT_SIGMA
                or (abs(l['gap'] - gap) > CONTACT_SIGMA and not recoil)):
            return None
        self._standoff_used = True
        l = dict(l, step_limit_mm=min(ahead, self._standoff_remaining), standoff=True)
        self.queue_side_clearance(l, yaw)
        self.log(ev='side_standoff', gap_mm=round(l['gap'], 1), ahead_mm=round(a['gap'], 1))
        return l

    def queue_side_clearance(self, reading, yaw):
        """A side observation can authorize one step only after a later complete bilateral check."""
        self._verified_side = dict(reading=reading, yaw=yaw, k=self.k, fronts_clear=False)
        self.side_witness_needed = self.front_check_needed = True

    def recover_side_contact(self, gap, *, edge_ahead=False):
        """Approach a face observed by the middle toe and verify the net gain after recoil."""
        target, tol = self.a.gap, self.a.gap_tol
        aim = target - tol / 2
        near = target + 0.75 * tol   # accept a verified contact clear of the tracking endpoint
        clearance = max(x8.EKF_BAND[0], target - 2 * tol)
        ratio = self.motion_table['strafe_left']['ratio']
        if self._recovery_count >= 2:
            supported = self._check_standoff(gap)
            if supported is not None:
                return supported
            self._stop_probe_recovery('repeated_side_recoil', previous_recoveries=self._recovery_count,
                                      gap_mm=round(gap, 1), last_recovery_pass=self._recovered_at)
        self._recovery_count += 1
        weak_gain = False
        diagnostic_used = False
        reading = None
        corrections = 0
        for attempt in range(1, 4):
            # On a grippy floor the full command could move the body. Preserve
            # clearance even in that case and split a large approach into pulses.
            move = min((gap - aim) / ratio, 1.5 * x8.STRAFE_MAX, gap - clearance)
            if move < 1:
                break
            predicted = self.strafe(move)
            corrections += 1
            # One slow stroke can verify either a near contact or partial progress.
            # A miss grants no movement budget. Keep the last confirmed reach as
            # the limit apart from the small debounce margin.
            reach = min(95.0, math.ceil(gap + SIDE_CONFIRM_MARGIN))
            reading = self.side(max_mm=reach)
            if not reading['contact']:
                self.verify_miss(reading, reach)
            if not reading['contact'] and reach < 95 and not diagnostic_used:
                # Recoil can take the toe outside the last observed range.
                # One stationary full stroke distinguishes that from losing
                # the face, without granting another blind move.
                diagnostic_used = True
                self.log(ev='side_recovery_witness', missed_limit_mm=reach)
                reach = 95.0
                reading = self.side(max_mm=reach)
                self.verify_miss(reading, reach)
            after = reading['gap']
            self.log(ev='short_recovery', attempt=attempt, command_mm=round(move, 1),
                     predicted_mm=round(predicted, 1), before_mm=round(gap, 1),
                     max_mm=reach, gap=after)
            if not reading['contact'] and edge_ahead and self.paired_front:
                edge_ahead = False
                placed = self._place_middle_along_edge()
                if placed is not None:
                    reading, after = placed, placed['gap']
                    self.log(ev='convex_edge_middle', gap_mm=round(after, 1) if after is not None else None)
            if not reading['contact']:
                break
            if after < x8.EKF_BAND[0]:
                self._stop_probe_recovery('side_clearance_too_small')
            if after <= near:
                self._recovered_at = self.k
                self._recovered_gap = after
                # The corrective stroke can itself push the body away. Verify at
                # the next front-cleared stop before resuming forward motion.
                self.side_witness_needed = True
                return reading
            # One contact can push the body back enough to hide a useful
            # strafe. Only a new measured clearance can authorize the retry.
            weak = gap - after < SIDE_PROGRESS_MM
            if weak and weak_gain:
                break
            weak_gain, gap = weak, after
        if reading is not None and reading['contact']:
            supported = self._check_standoff(reading['gap'])
            if supported is not None:
                return supported
        # The ordinary recovery has exhausted its measured corrections or its
        # one full-width verification. Only here can a different toe geometry
        # rescue tracking on a previously established face.
        if (reading is not None and getattr(self, 'toe_contacts', False) and self.paired_front
                and getattr(self, 'walls', None) and self.cur['yaw'] is not None
                and not getattr(self, '_span_used', False)):
            self._span_used = True
            if corrections >= 2:
                self._span_corrected = True
            face = self.side_span()
            if face is not None and (not reading['contact'] or abs(reading['gap'] - face['gap']) <= CONTACT_SIGMA):
                verified = self.confirm_span_gap(face)
                if verified is not None:
                    return verified
        self._stop_probe_recovery('short_side_contact_unconfirmed')

    def _side_needs_approach(self, gap):
        # A contact in the last millimetre of the tracking band leaves little
        # room for recoil before the next step. Recenter before that next probe.
        margin = min(1.0, self.a.gap_tol / 4)
        return gap >= self.a.gap + self.a.gap_tol - margin

    def confirm_span_gap(self, face):
        # Either hold this verified near stance or reserve one bounded lateral
        # correction from this interval of real contacts. Each established
        # middle-toe-loss episode shares the regular recovery budget.
        cap = self.a.gap + 0.75 * self.a.gap_tol
        gap = face['gap']
        if gap > cap:
            if self._recovery_count >= 2 or getattr(self, '_span_corrected', False):
                return None
            closest = min(g for _, g in face['points'])
            clearance = max(x8.EKF_BAND[0], self.a.gap - 2 * self.a.gap_tol)
            # Subtract the measurement uncertainty before budgeting displacement.
            aim = self.a.gap - self.a.gap_tol / 2
            ratio = self.motion_table['strafe_left']['ratio']
            move = min(x8.STRAFE_MAX, (gap - aim) / ratio, closest - CONTACT_SIGMA - clearance)
            if move < 1:
                return None
            self._recovery_count += 1
            self._span_corrected = True
            moved = self.strafe(move)
            self.log(ev='side_span_approach', command_mm=round(move, 1), predicted_mm=round(moved, 1))
            face = self.side_span()
            if face is None or face['gap'] > cap:
                self._stop_probe_recovery('side_span_approach_unconfirmed')
            gap = face['gap']
        self._span_verify = self.side_witness_needed = True
        self.front_check_needed = True
        self._recovered_at, self._recovered_gap = self.k, gap
        return dict(contact=True, gap=gap, after_strafe=True, source='side_span')

    def tracking_side(self, *, starting=False, verify_known=False):
        if not self.short_probes:
            return super().tracking_side()
        pending = getattr(self, '_verified_side', None)
        if pending is not None and getattr(self, '_following_step', False):
            self._verified_side = None
            # Both complete front negatives must follow the final side stroke
            # at this same stance. Another side stroke here could cause recoil.
            if (self.k != pending['k'] + 1 or not pending['fronts_clear']
                    or abs(x9_close.wrap(self.bot.yaw() - pending['yaw'])) > TURN_OK):
                self._stop_probe_recovery('side_standoff_unconfirmed')
            self.side_witness_needed = False
            step = min(self.a.step, x8.FRONT_SAFE / 2, PROBE_DX / 2,
                       pending['reading'].get('step_limit_mm', self.a.step))
            if pending['reading'].get('standoff'):
                # Without an along-wall reference, repeated side contacts alone
                # cannot prove forward movement. Spend at most one probe baseline
                # before another compact tracking contact or a wall transition.
                self._standoff_remaining -= step
            self.log(ev='side_standoff_step', gap_mm=round(pending['reading']['gap'], 1), step_limit_mm=step)
            return dict(pending['reading'], side_witness=True, step_limit_mm=step)
        limit = self.a.gap + self.a.gap_tol
        if (getattr(self, '_span_verify', False)
                and (self.k > self._recovered_at or not self.front_check_needed)):
            self._span_verify = False
            face = self.side_span()
            if (face is not None and not self._side_needs_approach(face['gap'])
                    and abs(face['gap'] - self._recovered_gap) <= CONTACT_SIGMA):
                reading = dict(contact=True, gap=face['gap'], side_witness=True, source='side_span')
                self.queue_side_clearance(reading, self.bot.yaw())
                return reading
            if (face is not None and face['gap'] > self.a.gap + .75 * self.a.gap_tol
                    and abs(face['gap'] - self._recovered_gap) <= CONTACT_SIGMA
                    and not getattr(self, '_span_corrected', False)):
                # The front probes can push the body out of the short band.
                # A fresh, consistent line may authorize the one correction
                # still unused in this loss episode. No new distance allowance.
                verified = self.confirm_span_gap(face)
                if verified is not None:
                    return verified
            # A real middle touch can still identify the wall. If both
            # geometries fail here, do not mistake dropout for a true edge.
            reach = math.ceil(limit + SIDE_CONFIRM_MARGIN)
            reading = self.side(max_mm=reach)
            self.verify_miss(reading, reach)
            if not reading['contact']:
                self._stop_probe_recovery('side_span_unconfirmed')
        else:
            reading = self.side(max_mm=math.ceil(limit + SIDE_CONFIRM_MARGIN))
        short_hit = reading['contact']
        if short_hit:
            self._span_used = self._span_corrected = False
        else:
            self.verify_miss(reading, math.ceil(limit + SIDE_CONFIRM_MARGIN))
            if starting:
                face = self.side_span(starting=True, middle_missed=True)
                if face is not None:
                    return dict(contact=True, gap=face['gap'], start_face=face, source='side_span')
            startup_heading = (self.k == 1 and getattr(self, 'toe_contacts', False) and self.paired_front
                               and self.wall_yaw is not None and getattr(self, '_mark', None) is None
                               and (verify_known or self.cur.get('yaw') is not None))
            if startup_heading and not getattr(self, '_span_used', False):
                # During initial alignment retain the compact corroboration.
                # On subsequent passes a short L miss goes directly to full L,
                # preserving the normal wall-end observation and corner path.
                reach = math.ceil(limit + SIDE_CONFIRM_MARGIN + CONTACT_SIGMA)
                reading = self.side(max_mm=min(95,reach))
                self.verify_miss(reading, min(95,reach))
                if not reading['contact']:
                    self._span_used = True
                    face = self.side_span()
                    if face is not None:
                        verified = self.confirm_span_gap(face)
                        if verified is not None:
                            return verified
            if not reading['contact']:
                reading = self.side(max_mm=95.0)
                self.verify_miss(reading, 95)
        if reading['contact']:
            # Two independent, short-range contacts can straddle the nominal
            # approach threshold by less than the toe's measurement noise.
            previous = getattr(self, '_recovered_gap', None)
            agrees = (short_hit and self.side_witness_needed and self.k == self._recovered_at + 1
                      and previous is not None and abs(reading['gap'] - previous) <= CONTACT_SIGMA)
            if self._side_needs_approach(reading['gap']) and not agrees:
                reading = dict(self.recover_side_contact(reading['gap']), after_strafe=True)
            elif short_hit:
                if self.side_witness_needed:
                    if reading['gap'] < x8.EKF_BAND[0]:
                        self._stop_probe_recovery('side_clearance_too_small')
                    self.log(ev='side_witness', gap_mm=round(reading['gap'], 1))
                    self.check_outward_after_recovery()
                    self.side_witness_needed = False
                    reading = dict(reading, side_witness=True)
                if self.k > self._recovered_at:
                    self._recovery_count = 0
                    if reading['gap'] < self.a.gap + self.a.gap_tol - CONTACT_SIGMA:
                        self._standoff_used = False
                        self._standoff_remaining = PROBE_DX
        return reading

    def check_outward_after_recovery(self):
        """A shallow outward bend can appear as a sequence of successful gap recoveries."""
        if not (self.short_probes and getattr(self, 'toe_contacts', False) and self.paired_front
                and self.wall_yaw is not None and self._mark is None):
            return
        previous = getattr(self, '_last_witness_site', None)
        self._last_witness_site = (self._wid, self.k, self.dist)
        if previous is None:
            return
        wall, k, distance = previous
        if wall != self._wid or not 0 < self.k - k <= 4 or self.dist - distance < self.a.step * 0.5:
            return
        self._last_witness_site = None
        initial = self.bot.yaw()
        self.front_check_needed = True
        try:
            with self.control_side_probes():
                face = acquire_side_line(self.bot, self.a.gap + self.a.gap_tol + CONTACT_SIGMA,
                                         angle_limit=45, yaw_tolerance=TURN_CONFIRM_DIR, line_tolerance=TURN_LINE)
        except IncompleteSideWitness as error:
            self._stop_probe_recovery('side_witness_incomplete', detail=str(error))
        if face is None or min(g for _, g in face['points']) <= AP_TOUCH:
            return
        direction = initial + face['angle']
        turn = x9_close.wrap(direction - self.wall_yaw)
        self.log(ev='recovery_face', turn=round(turn, 1), measured=round(face['angle'], 1))
        if HEADING_CORNER_DEG <= turn <= 45:
            # A second line observation is required after rotating onto this face.
            self._new_bend = (self._wid, self.wall_yaw, direction)

    def _keep_side_reading(self, reading, fallback=None, *, edge_ahead=False):
        """Use a fresh L contact directly. A/P alone cannot authorize an approach."""
        if self.short_probes and not reading['contact']:
            # A/P can move the body. Its mean describes the earlier pose. A
            # missed L must not reset the gap or allow the odd-pass walk.
            self.side_witness_needed = True
            self._recovered_gap = None
            self.log(ev='side_witness_pending', ap_gap_mm=round(fallback, 1) if fallback is not None else None)
            return None
        if self.short_probes and reading['contact'] and self._side_needs_approach(reading['gap']):
            gap = self.recover_side_contact(reading['gap'], edge_ahead=edge_ahead)['gap']
            self.ekf_start(gap)
            return gap
        return self.keep_gap(reading['gap'] if reading['contact'] else fallback)

    def _keep_gap(self, gap, tries=3):
        if not self.short_probes or gap is None:
            return super()._keep_gap(gap, tries)
        if gap < self.a.gap - self.a.gap_tol:
            move = max(-x8.STRAFE_MAX, gap - self.a.gap)
            self.strafe(move)
        elif gap <= self.a.gap + self.a.gap_tol:
            return gap
        # Some callers pass an A/P average after turning. Only a current
        # middle-toe observation may authorize a sideways approach.
        reading = self.tracking_side()
        return reading['gap'] if reading['contact'] else None

    def _front_point(self, f):
        """Append a confirmed front contact to the next wall."""
        if self.toe_contacts:
            bx, by, _ = f['contact_point']
        elif f.get('left'):
            bx, by = f['bx'], f['by']
        else:
            bx, by = x8.L1_X + self.front_distance(f), L1_Y
        p = self._body_to_world(bx, by)
        point = (round(p[0], 1), round(p[1], 1), 'G' if f.get('left') else 'F')
        if self.toe_contacts:
            point += (dict(side=f['side'], contact_point=f['contact_point'], probe_frame=f.get('probe_frame')),)
        self.pending.append(point)

    @property
    def paired_front(self):
        return self.toe_contacts and getattr(self.a, 'right_probe', False)

    def _right_front(self):
        """Recheck at the same stop. A shortened miss cannot clear the next forward step."""
        first = self.bot.probe('H', max_mm=x8.FRONT_MAX, lift_mm=x8.FRONT_LIFT)
        if not first['contact']:
            return first
        hits = [first]
        for limit in (min(x8.FRONT_MAX, first['ext'] + 15), x8.FRONT_MAX):
            repeat = self.bot.probe('H', max_mm=limit, lift_mm=x8.FRONT_LIFT)
            if repeat['contact']:
                if any(math.dist(hit['contact_point'][:2], repeat['contact_point'][:2]) <= x8.G_REPEAT_TOL_MM
                       for hit in hits):
                    self.log(ev='right_front_confirm', ext=repeat['ext'])
                    return repeat
                hits.append(repeat)
        closest = min(hits, key=self.front_distance)
        self.log(ev='right_front_unconfirmed', ext=closest['ext'], hits=len(hits),
                 face_search=bool(getattr(self, '_face_search', False)), probe_frame=closest.get('probe_frame'))
        return dict(closest, guard_only=True, guard_ranges=[self.front_distance(hit) for hit in hits])

    def front(self):
        """Check both front feet from this stop. Straight contact preempts an ahead-left hint."""
        self._right_block = self._front_chord = None
        left = super().front()
        selected = left
        if self.paired_front:
            right = self._right_front()
            pending = getattr(self, '_verified_side', None)
            if pending is not None:
                left_limit = x8.G_MAX if left.get('side') == 'G' else x8.FRONT_MAX
                pending['fronts_clear'] = all(
                    not r['contact'] and r.get('by') == 'max_reach' and r['ext'] >= limit
                    for r, limit in ((left, left_limit), (right, x8.FRONT_MAX)))
            self.front_check_needed = False
            if right['contact']:
                left_ahead = left['contact'] and not left.get('left')
                if not left_ahead and right.get('contact_point') is not None:
                    # Aim a subsequent side probe at the obstructed corridor.
                    # An unconfirmed toe can guide a search but cannot define a wall.
                    self._right_block = self._body_to_world(*right['contact_point'][:2])
                elif left_ahead and not right.get('guard_only') and left.get('contact_point') and right.get('contact_point'):
                    # Both straight strokes reached forward at the same stance.
                    # Their chord gives a search heading, even when the nearer
                    # leg alone would point off the end of the new face.
                    lx, ly = left['contact_point'][:2]
                    rx, ry = right['contact_point'][:2]
                    self._front_chord = self.bot.yaw() + math.degrees(math.atan2(ry - ly, rx - lx))
                    self._right_block = self._body_to_world((rx + lx) / 2, (ry + ly) / 2)
                if not left_ahead or self.front_distance(right) < self.front_distance(left):
                    selected = right
                if selected.get('guard_only'):
                    # Block the current forward move. Only a confirmed toe can enter
                    # the map; the caller can still verify the wall with side probes.
                    if left_ahead:
                        self._front_point(left)
                        selected = dict(selected, confirmed_left=True,
                                        left_hint=self.pending[-1] if left.get('probe_frame') is not None else None)
                    return selected
        if selected['contact']:
            self._front_point(selected)
        return selected

    def review_front_guard(self, blocked):
        """A nonrepeatable H hit brakes this pass. Check a second toe height before a turn."""
        if blocked.get('confirmed_left'):
            return blocked
        ranges = blocked['guard_ranges']
        witness = self.bot.probe('H', max_mm=x8.FRONT_MAX, lift_mm=25)
        previous = self._front_guard
        def supported(reading):
            return any(abs(self.front_distance(reading) - d) <= x8.G_REPEAT_TOL_MM for d in ranges)

        if witness['contact']:
            if supported(witness):
                self._front_point(witness)
                self.log(ev='front_guard_confirm', gap_mm=round(self.front_distance(witness), 1), lift_mm=25)
                return witness
            # Both heights indicate an obstruction, but the ranges conflict.
            # Only the side probes may establish a new wall.
            self.log(ev='front_guard_obstructed', side='H', lift_mm=25)
            return blocked
        if witness['ext'] < x8.FRONT_MAX or witness.get('by') == 'aborted':
            self._stop_probe_recovery('front_guard_incomplete')

        # A recurring obstruction in the same right-toe corridor can authorize a
        # side-line search. Its uncertain point never becomes a map measurement.
        # Include zero displacement in the interval because feet can slip in place.
        if previous and previous['wall'] == self._wid:
            old_pose, old_yaw = previous['pose'], previous['yaw']
            yaw = self.bot.yaw()
            c, s = x9_close.unit(old_yaw)
            dx, dy = self.pose[0]-old_pose[0], self.pose[1]-old_pose[1]
            along, across = dx*c + dy*s, -dx*s + dy*c
            if (0 <= along <= x8.FRONT_MAX and abs(across) <= CONTACT_SIGMA
                    and abs(x9_close.wrap(yaw - old_yaw)) <= TURN_CONFIRM_DIR
                    and any(-x8.G_REPEAT_TOL_MM <= old-new <= along+x8.G_REPEAT_TOL_MM
                            for old in previous['ranges'] for new in ranges)):
                self.log(ev='front_guard_recurs', along_mm=round(along, 1))
                return blocked
        # A short repeat can miss an actual obstruction near its reach limit.
        # To release the brake require complete, slow straight strokes by BOTH
        # front feet, then the ordinary G/H check on the next pass as well.
        for side in ('F', 'H'):
            clear = self.bot.probe(side, max_mm=x8.FRONT_MAX, lift_mm=x8.FRONT_LIFT)
            if clear['contact']:
                if side == 'H' and supported(clear):
                    self._front_point(clear)
                    return clear
                self.log(ev='front_guard_obstructed', side=side, lift_mm=x8.FRONT_LIFT)
                return blocked
            if clear['ext'] < x8.FRONT_MAX or clear.get('by') == 'aborted':
                self._stop_probe_recovery('front_guard_incomplete')
        limit = min(x8.FRONT_SAFE / 2, max(CONTACT_SIGMA, min(ranges) / 2))
        self._front_guard = dict(wall=self._wid, pose=tuple(self.pose), yaw=self.bot.yaw(),
                                 ranges=ranges, limit=limit, travel=0.0)
        self.log(ev='front_guard_clear', step_limit_mm=round(limit, 1), watch_mm=x8.FRONT_MAX)
        return None

    def front_g(self, fwd=x8.G_FWD):
        f = super().front_g(fwd)
        if f['contact'] and fwd != x8.G_FWD and (f.get('left') or self.toe_contacts):
            self._front_point(f)
        return f

    def ap_points(self, w):
        self._point(PROBE_DX, w['gap_a'], 'A')
        self._point(-PROBE_DX, w['gap_p'], 'P')

    # ---------- alignment / corners ----------
    def heading_align(self):
        """The heading check's A/P (EKF slip too big). Uses the corner settle's wall_angle_any(): with the
        nose far out A misses (sim, 33 deg off), and X8's align would call that a wall end. The turn it
        took comes out of the slip estimate; the wall's direction and its first corner change with it.
        Returns the residual (0) or None if no wall was found."""
        old_yaw = self.wall_yaw
        self._sat = 0
        checking = self.toe_contacts and old_yaw is not None
        n_points, n_angles = len(self.cur['pts']), len(self._apy)
        if checking:
            self._mark = n_points
            frame = (self.bot.link.frame or {}).get('frame')
            self._heading_stage = (n_angles, len(self._straight_chain.readings.get(self._wid, [])), frame)
        w = self.wall_angle_any()
        if checking:
            self._mark = None
            self._heading_stage = None
        if w is None:
            if checking:
                del self.cur['pts'][n_points:]
                del self._apy[n_angles:]
            self.log(ev='heading_checked', angle=None)
            return None
        measured = self.bot.yaw() + w['deg']
        turn = x9_close.wrap(measured - old_yaw) if checking else 0.0
        if checking and abs(turn) >= HEADING_CORNER_DEG:
            del self.cur['pts'][n_points:]
            del self._apy[n_angles:]
            if abs(turn) <= CORNER_RANGE[1] and self.confirm_side_transition(old_yaw, measured):
                return 0.0
            self._turn_in_steps(x9_close.wrap(old_yaw - self.bot.yaw()))
            self._heading_check = False
            self.need_align = False
            self.log(ev='heading_candidate_rejected', change=round(turn, 1))
            return 0.0
        extra = self.bot.turn(w['deg']) if abs(w['deg']) > 2.0 else 0.0
        self.wall_yaw = self.bot.yaw() + (w['deg'] - extra)
        change = x9_close.wrap(self.wall_yaw - old_yaw) if old_yaw is not None else w['deg']
        if self.short_probes and checking:
            self.check_repeated_alignment(change)
        if self.ekf is not None:
            self.ekf.x[1] -= change              # the 'slip' was this much heading error
            if abs(change) <= 4.0:               # heading was right: the slip is real (X8 wall A ~32)
                slip = abs(self.ekf.n) if self.short_probes else self.ekf.steering_neutral(self.a.step)
                self._n_check = slip + EKF_CHECK_OK
            self.bot.drift_deg = self.ekf.steering_neutral(self.a.step)
        if abs(change) > 2.0:
            if self.walls:
                self.cur['yaw'] = self.wall_yaw
                if self.cur['pts']:
                    self.set_line(self.cur, self.cur['pts'])
            if self.corners:
                self.corners[-1]['corner_deg'] = round(self.corners[-1]['corner_deg'] + change, 1)
        self.need_align = False
        self.log(ev='heading_checked', angle=round(w['deg'], 1), change=round(change, 1),
                 n=round(self.ekf.n, 1) if self.ekf is not None else None, next_check=round(self._n_check, 1))
        r = self.side()
        self._keep_side_reading(r, w['gap'])
        return 0.0

    def confirm_side_transition(self, yaw_old, candidate):
        """A heading recovery may have found the next wall rather than the old one."""
        self._trial_slip_count = len(self._n_walls)
        self.mark()
        self.pending.clear()
        self.wall_yaw = None
        self.new_heading()
        self._turn_in_steps(x9_close.wrap(candidate - self.bot.yaw()))
        w = self.sample_side_line()
        if w is None:
            # Reposition only from a measured gap; a direction sample alone
            # does not justify searching toward the wall.
            lp = self.bot.probe('L')
            if lp['contact']:
                error = lp['gap'] - self.a.gap
                self.strafe(max(-self.a.seek, min(self.a.seek, error)))
                w = self.sample_side_line()
        outward = x9_close.wrap(candidate - yaw_old) > 0.0
        advance = 0.0
        for check in range(3 if outward else 1):
            if w is not None:
                turn = x9_close.wrap(self.bot.yaw() + w['deg'] - yaw_old)
                if (abs(x9_close.wrap(self.bot.yaw() + w['deg'] - candidate)) <= AP_CONFIRM
                        and abs(turn) >= HEADING_CORNER_DEG and (turn > 0) == outward):
                    self.log(ev='side_transition_confirmed', corner=round(turn, 1), advance=round(advance))
                    self._shallow = True
                    return self.settle('convex' if outward else 'concave', yaw_old, w)
            if not outward or check == 2:
                break
            # At a shallow outside bend P may still hit the incoming wall after rotation.
            # Move one probe baseline along the candidate face, watching the front each time.
            moved, front = self.walk_watching(PROBE_DX)
            advance += moved
            if front is not None or moved < 1.0:
                break
            w = self.sample_side_line()
        if advance:
            self.walk(-advance)
        self.cancel_turn()
        self.wall_yaw = yaw_old
        return False

    def sample_side_line(self):
        n_points = len(self.cur['pts'])
        w = self.bot.wall_angle(None)
        if w is not None:
            lp = self.bot.probe('L')
            gap = (w['gap_a'] + w['gap_p']) / 2
            if lp['contact'] and min(w['gap_a'], w['gap_p'], lp['gap']) > AP_TOUCH and abs(lp['gap'] - gap) <= TURN_LINE:
                self._point(0.0, lp['gap'], 'L')
                return dict(deg=w['deg'], gap=gap)
        del self.cur['pts'][n_points:]
        return None

    def start_wall_angle(self):
        w = self.bot.wall_angle(max_mm=x8.EKF_BAND[1])
        if w is not None:
            return w
        a_hit, p_hit = self.bot.last_ap
        if not (a_hit or p_hit):
            # Try another physical line before moving the body with a long L.
            face = self.side_span(starting=True)
            if face is not None:
                return dict(deg=face['angle'])
        w = self.initial_ap_heading(a_hit, p_hit)
        if w is None and (a_hit or p_hit):
            face = self.side_span(starting=True)
            if face is not None:
                return dict(deg=face['angle'])
        return w

    def initial_ap_heading(self, a_hit, p_hit):
        center = self.tracking_side()
        if not center['contact']:
            return None
        if a_hit == p_hit:
            return self.bot.wall_angle(max_mm=x8.EKF_BAND[1])
        # At one stationary stop bracket the reachable offset toe with two
        # middle touches. Discard the slope if the probe displaced the body.
        side = 'A' if a_hit else 'P'
        limit = min(95, math.ceil(center['gap'] + PROBE_DX * math.tan(math.radians(AP_TRUST)) + CONTACT_SIGMA))
        offset = self.bot.probe(side, max_mm=limit)
        if not offset['contact']:
            return None
        check = self.side(max_mm=math.ceil(self.a.gap + self.a.gap_tol + SIDE_CONFIRM_MARGIN))
        if not check['contact'] or abs(check['gap'] - center['gap']) > CONTACT_SIGMA:
            return None
        dx = PROBE_DX if a_hit else -PROBE_DX
        gap = (center['gap'] + check['gap']) / 2
        angle = math.degrees(math.atan((offset['gap'] - gap) / dx))
        if min(check['gap'], center['gap'], offset['gap']) <= TURN_NEAR or abs(angle) > AP_TRUST:
            return None
        self._point(dx, offset['gap'], side)
        self.log(ev='start_side_line', side=side, gap=round(gap, 1), angle=round(angle, 1))
        return dict(deg=angle)

    def align(self):
        """Start (and any re-alignment): X8's align, plus the A/P points."""
        if self._heading_check or (self.toe_contacts and self.wall_yaw is not None and self.cur['yaw'] is not None):
            self._heading_check = False
            return self.heading_align()
        if self.short_probes and self.k == 1:
            reading = self.tracking_side(starting=True)
            if not reading['contact']:
                self._stop_probe_recovery('start_wall_out_of_reach')
            initial = reading.get('start_face')
            w = dict(deg=initial['angle']) if initial is not None else self.start_wall_angle()
            if w is None:
                self._stop_probe_recovery('start_heading_unconfirmed')
            turned = self.bot.turn(w['deg']) if abs(w['deg']) > 2.0 else 0.0
            self.wall_yaw = self.bot.yaw() + w['deg'] - turned
            self.need_align = False
            repeat = self.side_span() if initial is not None else None
            measured = self.confirm_span_gap(repeat) if repeat is not None else None
            if measured is None:
                measured = self.tracking_side(verify_known=True)
            if not measured['contact']:
                self._stop_probe_recovery('start_contact_lost')
            self.ekf_start(measured['gap'])
            self.log(ev='align', angle=round(w['deg'], 1), turned=round(turned, 1), gap=measured['gap'])
            res = w['deg'] - turned
        else:
            res = super().align()
        if res is not None and self.walls and self.cur['yaw'] is None:
            self.cur['yaw'] = self.wall_yaw
            if self.cur['pts']:
                self.set_line(self.cur, self.cur['pts'])
        return res

    def raw_wall_direction(self, wall_yaw):
        frame = self.bot._frame()
        offset = x9_close.wrap(wall_yaw - self.bot.frame_heading(frame))
        return frame['frame'] / 3000.0, frame['imu_yaw'] + offset

    def wall_drift_rate(self):
        rates = sorted(self._wall_rates.values())
        if len(rates) < 3:
            return None
        median = rates[len(rates)//2]
        coherent = [v for v in rates if abs(v-median) < 0.55]
        return sum(coherent)/len(coherent) if len(coherent) > len(rates)/2 else None

    def observe_wall_drift(self):
        self._inline_drift_probe = True
        try:
            self._observe_wall_drift()
        finally:
            self._inline_drift_probe = False

    def _observe_wall_drift(self):
        """Reobserve a wall after moving along it. Its physical direction is constant."""
        if not hasattr(self.bot, 'yaw_reference_frame') or self.wall_yaw is None:
            return
        minute = self._tmin()
        if self._drift_wall != self._wid:
            self._drift_wall = self._wid
            self._drift_sample = self.raw_wall_direction(self.wall_yaw)
            self._wall_observations = [self._drift_sample]
            self._next_drift_sample = minute + 1.5
        if self.short_probes and (self._recovery_count or self.last_gap is None or
                                    self.last_gap > self.a.gap + self.a.gap_tol):
            return
        if minute < self._next_drift_sample or self.dist < 80:
            return
        self._next_drift_sample = minute + 2.5
        n0, na = len(self.cur['pts']), len(self._apy)
        line = self.sample_side_line()
        del self.cur['pts'][n0:]
        del self._apy[na:]
        if line is None or abs(line['deg']) > AP_TRUST:
            return
        minute, direction = self.raw_wall_direction(self.bot.yaw() + line['deg'])
        t0, heading0 = self._drift_sample
        rate = x9_close.wrap(direction - heading0) / (minute - t0)
        if abs(rate) > 2.5:
            return
        self._wall_rates[self._wid] = rate
        # For the first long wall, several spaced, collinear observations can
        # establish the local reference before three distinct walls are available.
        observations = self._wall_observations
        observations.append((minute, direction))
        rates = [x9_close.wrap(h - heading0) / (t - t0) for t, h in observations[1:]]
        consistent = len(rates) >= 3 and max(rates[-3:]) - min(rates[-3:]) <= 0.55
        estimate = self.wall_drift_rate()
        if consistent and estimate is None:
            estimate = sorted(rates[-3:])[1]
        if estimate is not None and abs(estimate - self.bot.yaw_drift_dpm) > 0.12:
            self.bot.update_yaw_rate(estimate)
        if consistent:
            measured = self.bot.yaw() + line['deg']
            delta = x9_close.wrap(measured - self.wall_yaw)
            if 2.0 < abs(delta) <= AP_TRUST:
                # Only the reference for upcoming maneuvers changes here. The
                # already committed corner and its observed entry pose stay fixed.
                self.wall_yaw = measured
                self.log(ev='wall_reference', change=round(delta, 2), observations=len(rates))

    def increasing_gap(self, observed, predicted):
        """A reachable but receding face can be a shallow outside bend."""
        if self.toe_contacts and self.wall_yaw is not None and observed > predicted:
            # L was just measured. P is one probe baseline behind it; a nearer P
            # suggests the face is swinging out of reach ahead of the robot.
            rear = self.bot.probe('P')
            if rear['contact'] and min(rear['gap'], observed) > AP_TOUCH:
                angle = math.degrees(math.atan2(observed - rear['gap'], PROBE_DX))
                candidate = self.bot.yaw() + angle
                old = self.wall_yaw
                change = x9_close.wrap(candidate - old)
                if HEADING_CORNER_DEG <= change <= 55.0:
                    self.log(ev='receding_face', angle=round(change, 1))
                    if self.confirm_side_transition(old, candidate):
                        return False
                    self._turn_in_steps(x9_close.wrap(old - self.bot.yaw()))
        return super().increasing_gap(observed, predicted)

    def check_repeated_alignment(self, change):
        # Repeated A/P checks that call for almost no turn cannot resolve
        # tangential slip. Command odometry alone cannot clear this watchdog.
        recent = self._small_heading_checks
        if abs(change) > TURN_OK or (recent and self.k - recent[-1] > 3):
            recent.clear()
        if abs(change) <= TURN_OK:
            recent.append(self.k)
            if len(recent) >= 3:
                self._stop_probe_recovery('repeated_alignment_without_heading_error')

    def hold_far_gap(self, observed):
        if getattr(self, '_verified_side', None) is not None:
            return True
        if not self.toe_contacts or observed <= x8.EKF_BAND[1]:
            return False
        # A fixed sideways command can repeatedly undershoot on a slick floor.
        # Permit a normal guarded forward step only after both ends of the toe
        # baseline agree that this is still the same reachable straight wall.
        wall = self.wall_yaw
        if wall is not None and getattr(self, '_gap_hold_at', -2) >= self.k - 1:
            reading = self.bot.wall_angle(None)
            if reading is not None and abs(x9_close.wrap(self.bot.yaw() + reading['deg'] - wall)) <= TURN_OK:
                gap = (reading['gap_a'] + reading['gap_p']) / 2
                if abs(gap - observed) <= TURN_LINE and not self.front()['contact']:
                    self.log(ev='gap_advance', gap=round(observed, 1))
                    self._gap_hold_at = self.k
                    return False
        self._gap_hold_at = self.k
        self.log(ev='gap_hold', gap=round(observed, 1))
        self.need_align = self._heading_check = True
        return True

    def ekf_step(self):
        """X8's EKF step + the heading check (Dec 12 run 162420): a heading error looks like slip to the
        filter, which then crab-walks along the wall with the body turned. Slip above _n_check or the
        steering at its limit EKF_SAT_WALKS walks in a row -> A/P before the next step."""
        pending = getattr(self, '_verified_side', None)
        if pending is not None and (self.front_check_needed or pending['k'] == self.k):
            return False
        if getattr(self, '_span_verify', False) and self.k <= self._recovered_at:
            return False
        self._following_step = True
        try:
            ended = super().ekf_step()
        finally:
            self._following_step = False
        if ended or self.ekf is None or self.front_check_needed:
            return ended
        last = self.steps[-1] if self.steps else {}
        if last.get('ev') == 'walk':
            phi = last.get('phi', 0)
            saturated = phi <= x8.EKF_PHI[0] + 0.05 or phi >= x8.EKF_PHI[1] - 0.05
            self._sat = self._sat + 1 if saturated else 0
        slip = abs(self.ekf.n)
        if self.short_probes and self._recovery_count:
            return False
        if not self.need_align and (slip > self._n_check or self._sat >= EKF_SAT_WALKS):
            self.log(ev='heading_check', n=round(self.ekf.n, 1), sat=self._sat)
            self.need_align = True
            self._heading_check = True
        return False

    def wall_angle_any(self, allow_blind_seek=True):
        """Angle to the new wall after a coarse turn, for any corner angle. Returns dict(deg, gap)
        (deg > 0 = nose away from the wall) or None. A lateral search after a double miss
        is optional when the caller has already exhausted its turn search."""
        self.settled_lp = False
        for k in range(AP_TRIES):
            w = self.bot.wall_angle(None)
            if w is not None:
                self.log(ev='settle_ap', angle=round(w['deg'], 1), gap_a=round(w['gap_a'], 1), gap_p=round(w['gap_p'], 1))
                return dict(deg=w['deg'], gap=(w['gap_a'] + w['gap_p']) / 2)
            a_hit, p_hit = self.bot.last_ap
            gap_a, gap_p = self.bot.last_ap_gaps
            lp = self.bot.probe('L')
            if lp['contact']:
                self._point(0.0, lp['gap'], 'L')
            self.log(ev='settle_miss', a=int(a_hit), p=int(p_hit),
                     l=round(lp['gap'], 1) if lp['contact'] else None)
            if lp['contact'] and (a_hit or p_hit):
                # L (x = 0) and the probe that touched: 60 mm baseline
                if a_hit:
                    self._point(PROBE_DX, gap_a, 'A')
                    deg = math.degrees(math.atan2(gap_a - lp['gap'], LP_DX))
                else:
                    self._point(-PROBE_DX, gap_p, 'P')
                    deg = math.degrees(math.atan2(lp['gap'] - gap_p, LP_DX))
                self.log(ev='settle_lp', angle=round(deg, 1))
                if abs(deg) <= 12.0:
                    # small angle: the miss was the wall END (a short wall), the angle is good
                    self.settled_lp = True
                    return dict(deg=deg, gap=lp['gap'])
                self.bot.turn(deg)               # big: turn by it and measure A/P again
                continue
            if a_hit and not p_hit:
                self.bot.turn(-AP_STEP)          # rear far: nose toward the wall -> turn right
            elif p_hit and not a_hit:
                self.bot.turn(AP_STEP)           # front far: nose away -> turn left
            elif allow_blind_seek:
                self.strafe(self.a.seek)         # nothing anywhere: closer to the wall
            else:
                return None
        return None

    def checked_settle(self, kind, yaw_old):
        """wall_angle_any() with plausibility checks (Dec 12 run 162420): a residual over AP_CONVEX_MAX after
        a convex turn, over AP_TRUST after a concave one, or a corner outside CORNER_RANGE is not used as
        it is. Concave: turn by it and confirm with a second A/P. Convex / implausible corner: walk
        AP_VERIFY_WALK along the wall (P onto it) and measure again. Two rounds, then the last reading."""
        allow_blind_seek = kind != 'concave' or not self.toe_contacts
        n0 = len(self.cur['pts'])
        w = self.wall_angle_any(allow_blind_seek=allow_blind_seek)
        for k in range(2):
            if w is None or self.settled_lp:
                return w
            corner = x9_close.wrap(self.bot.yaw() + w['deg'] - yaw_old)
            bad_corner = not CORNER_RANGE[0] <= abs(corner) <= CORNER_RANGE[1]
            lim = AP_CONVEX_MAX if kind == 'convex' else AP_TRUST
            if abs(w['deg']) <= lim and not bad_corner:
                return w
            self.log(ev='ap_doubt', kind=kind, angle=round(w['deg'], 1), corner=round(corner, 1), round=k + 1)
            del self.cur['pts'][n0:]             # its points are not on the new wall (or not trusted)
            if kind == 'concave' and not bad_corner:
                turned = self.bot.turn(w['deg'])
                w2 = self.wall_angle_any(allow_blind_seek=allow_blind_seek)
                if w2 is not None and (self.settled_lp or abs(w2['deg']) <= AP_CONFIRM):
                    self.log(ev='ap_confirmed', first=round(w['deg'], 1), then=round(w2['deg'], 1))
                    return w2                    # already turned: settle turns by the remainder
                self.bot.turn(-turned)           # not confirmed: undo, then step along and measure again
                del self.cur['pts'][n0:]
            walked, fg = self.walk_watching(AP_VERIFY_WALK)
            self.log(ev='ap_verify_walk', walked=round(walked), front=round(fg, 1) if fg is not None else None)
            n0 = len(self.cur['pts'])
            w = self.wall_angle_any(allow_blind_seek=allow_blind_seek)
        if w is not None:
            self.log(ev='ap_doubt_kept', angle=round(w['deg'], 1))
        return w

    def record_corner(self, corner):
        # Keep the contact-time turn separate from later wall-heading corrections.
        if self.toe_contacts:
            if not self.corners:
                self._opening_contact_turn = corner['corner_deg']
            self._latest_contact_turn = corner['corner_deg']
        self.corners.append(corner)

    def settle(self, kind, yaw_old, w=None):
        """After a corner turn: find the new wall's direction (w = an A/P already taken parallel to it, from
        the stepped turn; else the settle search), start its record, check the loop."""
        if w is not None:
            self.settled_lp = False
        elif kind == 'convex':
            w = self.convex_settle(yaw_old)
        else:
            w = self.checked_settle(kind, yaw_old)
        mark = self._mark
        has_points = bool(self.pending) or (mark is not None and len(self.cur['pts']) > mark)
        if w is None or not has_points:
            if mark is not None:
                self.cancel_turn()
            self.wall_yaw = yaw_old
            self.log(ev='lap_stop', reason='wall_unconfirmed' if w is None else 'wall_points_missing', kind=kind)
            print('  no wall after the corner turn: stopping')
            return False
        extra = self.bot.turn(w['deg']) if abs(w['deg']) > 2.0 else 0.0
        self.wall_yaw = self.bot.yaw() + (w['deg'] - extra)
        self.need_align = False
        self.trend_ref, self.trend = None, []
        self.new_wall = True
        self._n_check, self._sat, self._heading_check = EKF_N_CHECK, 0, False
        self._ignore_left = False
        self._shallow_retry_at = 0
        self._turn_retries = 0
        corner = x9_close.wrap(self.wall_yaw - yaw_old)
        prev = self.cur
        prev['length_odo'] = round(self.dist)
        moved = self._take_settle_points()
        if self.toe_contacts and moved:
            # Only send a front point to the graph after the new wall has been
            # identified. Check isolated candidates against the settled line.
            nx, ny = -math.sin(math.radians(self.wall_yaw)), math.cos(math.radians(self.wall_yaw))
            offset = sum(nx * x + ny * y for x, y, *_ in moved) / len(moved)
            self.pending = [p for p in self.pending if len(p) == 3 or abs(nx * p[0] + ny * p[1] - offset) <= SHIFT_MAX]
        if self.toe_contacts:
            for point in self.pending:
                if len(point) == 4:
                    self.bot._event('front_contact', observed_wall=len(self.walls), **point[3])
        self.new_wall_record()
        self.cur['yaw'] = self.wall_yaw
        # the new wall's line: from the front / sweep contact made BEFORE the turn if there is one
        # (the turn's own shift is then measured, not assumed), else from the A/P after it
        before = list(self.cur['pts'])
        self.set_line(self.cur, before or moved)
        if before and moved:
            nx, ny = self._normal(self.cur)
            e = sum(nx * x + ny * y for x, y, *_ in moved) / len(moved) - self.cur['off']
            if abs(e) > SHIFT_MAX:               # the front / sweep point was not on this wall
                self.log(ev='turn_shift_ignored', across=round(e, 1))
                self.set_line(self.cur, moved)
                e = 0.0
            self.pose[0] -= e * nx
            self.pose[1] -= e * ny
            moved = [(round(x - e * nx, 1), round(y - e * ny, 1), k) for x, y, k in moved]
            self.log(ev='turn_shift_seen', across=round(e, 1))
        self.cur['pts'] += moved
        self.dist = 0.0
        cs = x9_close.corners(self.walls) if all(len(w_['pts']) for w_ in self.walls) else []
        pos = cs[-1] if cs else None
        self.record_corner(dict(n=len(self.corners) + 1, kind=kind, corner_deg=round(corner, 1),
                                 x=round(pos[0]) if pos else None, y=round(pos[1]) if pos else None,
                                 t=time.strftime('%H:%M:%S')))
        total = sum(c['corner_deg'] for c in self.corners)
        print(f'  ==> {kind.upper()} corner {len(self.corners)}: {corner:+.1f} deg, sum {total:+.1f}'
              + (f', at ({pos[0]/10:.0f}, {pos[1]/10:.0f}) cm' if pos else ''))
        r = self.side()
        self._keep_side_reading(r, w['gap'], edge_ahead=kind == 'convex' and w.get('edge_ahead', False))
        if self.settled_lp:
            self.refine_angle()
        if self.toe_contacts and hasattr(self.bot, 'yaw_reference_frame'):
            self._straight_chain.commit(self._wid, self._tmin())
        if len(self.corners) == 1 and hasattr(self.bot, 'yaw_reference_frame'):
            self._first_return_heading = self.raw_wall_direction(self.wall_yaw)
            self._opening_rate = getattr(self.bot, 'start_stationary_rate', None)
        if self.loop_closed():
            return True
        if self.a.height:
            self.measure_height()
        return True

    def scan_convex_line(self, yaw_old, first):
        """Reacquire an oblique wall by rotation, confirming a line with three toe contacts.
        Restore the entry heading if no consistent outgoing line is seen.
        """
        origin = self.bot.yaw()
        sign = -1.0 if first <= 0.0 else 1.0
        offsets = [first, 22.0 * sign, -22.0 * sign, 42.0 * sign, -42.0 * sign]
        tried = []
        for offset in offsets:
            if any(abs(offset - other) < 6.0 for other in tried):
                continue
            tried.append(offset)
            self._turn_in_steps(x9_close.wrap(origin + offset - self.bot.yaw()))
            n0 = len(self.cur['pts'])
            line = self.sample_side_line()
            if line is not None and abs(line['deg']) <= AP_TRUST:
                direction = self.bot.yaw() + line['deg']
                angle = x9_close.wrap(direction - yaw_old)
                if 18.0 <= angle <= 155.0:
                    self._turn_in_steps(x9_close.wrap(direction - self.bot.yaw()))
                    repeat = self.sample_side_line()
                    if repeat is not None and abs(repeat['deg']) <= AP_CONFIRM:
                        self.log(ev='convex_scan_confirm', angle=round(angle, 1))
                        return repeat
            del self.cur['pts'][n0:]
        self._turn_in_steps(x9_close.wrap(origin - self.bot.yaw()))
        return None

    def convex_settle(self, yaw_old):
        """Dec 15 lap 10 (Sean: the gyro gives the wall angle): after a convex turn the wall direction is the
        gyro's +90. Lap 10 wall E: A touched at gap 0 (toe on the wall), L + A then read 25.6 deg and the robot
        turned away from the wall by it, then walked 200 mm to verify and lost E. Here the heading is only
        squared to the gyro's 90; A/P may correct it by at most CONVEX_DEV. Misses and touches are fixed by
        strafing (and at most CONVEX_WALK_MAX of walking when only P is off a short wall), never by turning.
        Returns dict(deg, gap) like wall_angle_any (deg relative to the current heading)."""
        self.settled_lp = False
        target = yaw_old + 90.0
        d = x9_close.wrap(target - self.bot.yaw())
        if abs(d) > 2.0:
            self.bot.turn(d)
        walked = 0.0
        scanned = False
        previous_partial = None
        for k in range(CONVEX_AP_TRIES):
            w = self.bot.wall_angle(None)
            a_hit, p_hit = self.bot.last_ap
            gap_a, gap_p = self.bot.last_ap_gaps
            touch = (a_hit and gap_a <= CONVEX_TOUCH) or (p_hit and gap_p <= CONVEX_TOUCH)
            if w is not None and not touch:
                dev = x9_close.wrap(self.bot.yaw() + w['deg'] - target)
                gap = (w['gap_a'] + w['gap_p']) / 2
                if abs(dev) <= CONVEX_SETTLE_DEV:
                    self.log(ev='convex_ap', angle=round(w['deg'], 1), dev=round(dev, 1),
                             gap_a=round(w['gap_a'], 1), gap_p=round(w['gap_p'], 1))
                    return dict(deg=w['deg'], gap=gap)
                # a big A/P after a gyro turn = a probe on something else (wall end, notch): keep the gyro,
                # only use the gap
                if self.toe_contacts and not scanned:
                    scanned = True
                    candidate = self.scan_convex_line(yaw_old, w['deg'])
                    if candidate is not None:
                        return candidate
                self.log(ev='convex_ap_ignored', angle=round(w['deg'], 1), dev=round(dev, 1))
                return dict(deg=x9_close.wrap(target - self.bot.yaw()), gap=gap)
            self.log(ev='convex_miss', round=k + 1, a=round(gap_a, 1) if a_hit else None,
                     p=round(gap_p, 1) if p_hit else None)
            if self.toe_contacts and not touch and a_hit != p_hit:
                lp = self.bot.probe('L')
                if lp['contact'] and lp['gap'] > CONVEX_TOUCH:
                    diff = gap_a - lp['gap'] if a_hit else lp['gap'] - gap_p
                    angle = math.degrees(math.atan2(diff, PROBE_DX))
                    dev = x9_close.wrap(self.bot.yaw() + angle - target)
                    if abs(dev) <= CONVEX_DEV:
                        self._point(0.0, lp['gap'], 'L')
                        self.log(ev='convex_side_confirm', angle=round(angle, 1), gap=round(lp['gap'], 1))
                        return dict(deg=x9_close.wrap(target - self.bot.yaw()), gap=lp['gap'],
                                    edge_ahead=a_hit and not p_hit)
                    direction = self.bot.yaw() + angle
                    if 18 <= x9_close.wrap(direction - yaw_old) <= 155:
                        # Two partial lines at separated, front-cleared stops
                        # can locate an oblique face. A fresh full line must
                        # confirm the tangent once the body turns parallel.
                        if (not scanned and previous_partial is not None and walked > previous_partial[0] + 1
                                and abs(x9_close.wrap(direction - previous_partial[1])) <= AP_CONFIRM):
                            scanned = True
                            candidate = self.scan_convex_line(yaw_old, angle)
                            if candidate is not None:
                                return candidate
                        previous_partial = (walked, direction)
                if a_hit and not p_hit and gap_a > CONVEX_TOUCH and walked < CONVEX_WALK_MAX:
                    # The forward stroke reaches the face; L and P may still be
                    # behind its endpoint. Translate before scanning; turning
                    # on a slippery floor can move all three toes out of reach.
                    n_pending = len(self.pending)
                    self._face_search = True
                    try:
                        step, obstacle = self.walk_watching(min(PROBE_DX, CONVEX_WALK_MAX - walked))
                    finally:
                        self._face_search = False
                        del self.pending[n_pending:]
                    walked += step
                    if step > 1.0 and obstacle is None:
                        self.log(ev='convex_extend_baseline', walked=round(step,1))
                        continue
            if self.toe_contacts and not touch and (a_hit or p_hit) and not scanned:
                scanned = True
                candidate = self.scan_convex_line(yaw_old, -20.0 if a_hit else 20.0)
                if candidate is not None:
                    return candidate
            if touch:
                self.strafe(-AP_BACKOFF)             # toe against the wall: away from it
            elif a_hit and not p_hit and walked < CONVEX_WALK_MAX:
                w2, fg = self.walk_watching(self.a.step)   # P not beside the new wall yet: one step on
                walked += w2
                if fg is not None or w2 < 1.0:
                    break
            else:
                self.strafe(self.a.seek)             # a toe out of reach: closer to the wall
            d = x9_close.wrap(target - self.bot.yaw())
            if abs(d) > 2.0:
                self.bot.turn(d)
        # no clean A/P: the gyro's direction, the gap from L (strafe in until L touches)
        moved = 0.0
        lp = self.bot.probe('L')
        while not lp['contact'] and moved < self.a.seek_max:
            moved += self.strafe(self.a.seek)
            lp = self.bot.probe('L')
        if lp['contact'] and lp['gap'] <= CONVEX_TOUCH:
            self.strafe(-AP_BACKOFF)
            lp = self.bot.probe('L')
        self.log(ev='convex_gyro_only', l=round(lp['gap'], 1) if lp['contact'] else None, strafed=round(moved))
        if not lp['contact']:
            return None
        if self.toe_contacts:
            # A bearing from the gyro and a single L cannot establish a new
            # face. Once L is back in range, remeasure the outgoing line.
            line = self.sample_side_line()
            if line is None or abs(x9_close.wrap(self.bot.yaw() + line['deg'] - target)) > CONVEX_DEV:
                return None
            return line
        self._point(0.0, lp['gap'], 'L')
        return dict(deg=x9_close.wrap(target - self.bot.yaw()), gap=lp['gap'])

    def wall_ended(self, last):
        """Dec 15 lap 10: an L miss right after a corner (wall E, 100 mm in) was taken as the wall's end and
        the robot swept for an end that was not there. Within NEW_WALL_SEEK of the corner, look for the wall
        sideways first (at most 2 seek strafes); only then is it the end."""
        if self.walls and len(self.corners) and self.dist < NEW_WALL_SEEK:
            moved = 0.0
            for k in range(2):
                moved += self.strafe(self.a.seek)
                r = self.side()
                if r['contact']:
                    self.log(ev='new_wall_seek', moved=round(moved), gap=round(r['gap'], 1))
                    self.last_gap = None
                    return self._keep_side_reading(r) is None
            self.log(ev='new_wall_seek', moved=round(moved), gap=None)
            return True
        return super().wall_ended(last)

    def convex_check(self, w, yaw_old):
        """Dec 15 lap 9 (Sean: trust the gyro's turn): the convex turn is a gyro turn of +90; the settle's
        L+P / A/P corrections added 23 + 13 deg (the corner read 125, truth 90) and bent walls E and F.
        A wall direction more than CONVEX_DEV from the gyro's 90 needs a second A/P after a step that gives
        the same direction (within CONVEX_AGREE); else the gyro's 90 is kept."""
        dir1 = self.bot.yaw() + w['deg']
        dev = x9_close.wrap(dir1 - yaw_old - 90.0)
        if abs(dev) <= CONVEX_DEV:
            return w
        self.log(ev='convex_doubt', dev=round(dev, 1), angle=round(w['deg'], 1))
        for k in range(2):
            walked, fg = self.walk_watching(AP_VERIFY_WALK)
            w2 = self.bot.wall_angle(None)
            if w2 is None:
                continue
            dir2 = self.bot.yaw() + w2['deg']
            d = x9_close.wrap(dir2 - dir1)
            self.log(ev='convex_recheck', walked=round(walked), angle=round(w2['deg'], 1), change=round(d, 1))
            if abs(d) <= CONVEX_AGREE:
                self.settled_lp = False
                return dict(deg=w2['deg'], gap=(w2['gap_a'] + w2['gap_p']) / 2)
            dir1 = dir2
        deg = x9_close.wrap(yaw_old + 90.0 - self.bot.yaw())
        self.log(ev='convex_gyro', deg=round(deg, 1))
        self.settled_lp = False
        return dict(deg=deg, gap=w['gap'])

    def refine_angle(self):
        """The corner was settled with L + A or L + P (60 mm baseline, ~2x the angle noise of A/P):
        walk one step along the new wall and measure A/P (120 mm); if the wall goes on, that
        direction replaces the settle one (and the corner angle with it). On a short wall (a wall
        ahead already) the L + A/P angle stays."""
        walked, fg = self.walk_watching(self.a.step)
        if fg is not None or walked < 1:
            self.log(ev='refine_skip', front=round(fg, 1) if fg is not None else None)
            return
        w = self.bot.wall_angle(None)
        if w is None:
            self.log(ev='refine_skip', front=None)
            return
        new = self.bot.yaw() + w['deg']
        d = x9_close.wrap(new - self.wall_yaw)
        self.log(ev='refine_ap', angle=round(w['deg'], 1), change=round(d, 1))
        if abs(d) > REFINE_MAX:
            return                               # the two disagree badly: keep the first
        if abs(w['deg']) > 2.0:
            self.bot.turn(w['deg'])
        self.wall_yaw = new
        self.cur['yaw'] = new
        c = self.corners[-1]
        c['corner_deg'] = round(c['corner_deg'] + d, 1)
        print(f'  corner {c["n"]} refined with A/P after one step: {c["corner_deg"]:+.1f} deg ({d:+.1f})')

    def _take_settle_points(self):
        """Points logged since the coarse turn started belong to the new wall."""
        mark = getattr(self, '_mark', None)
        if mark is None:
            return []
        pts = self.cur['pts'][mark:]
        del self.cur['pts'][mark:]
        self._mark = None
        return pts

    def slip_prior(self):
        """Dec 15 (ripple, DRIFT_DEG 0): every new wall restarted the slip filter at 0 although the run had
        already learned ~15-24 deg on every wall, so each wall began by drifting off (lap 9: L gap 44 -> 74,
        35 -> 61). Start each new wall from the median slip learned so far in THIS run (none: EKF_N0)."""
        return sorted(self._n_walls)[len(self._n_walls) // 2] if self._n_walls else x8.EKF_N0

    def new_heading(self):
        if self.a.ctrl == 'ekf':
            self.bot.drift_deg = self.slip_prior()
            if self.motion_table is not None:
                prior = x8.GapEKF(self.a.gap, n0=self.bot.drift_deg, motion_table=self.motion_table)
                self.bot.drift_deg = prior.steering_neutral(self.a.step)

    def ekf_start(self, gap):
        if self.a.ctrl == 'ekf' and gap is not None and (self.ekf is None or self.new_wall):
            self.ekf = x8.GapEKF(gap, n0=self.slip_prior(), motion_table=self.motion_table,
                                 gap_sigma=self.gap_sigma)
            self.new_wall = False
            self.bot.drift_deg = self.ekf.steering_neutral(self.a.step)
            return
        super().ekf_start(gap)

    def mark(self):
        self._verified_side = None
        self._span_verify = False
        self._trial_slip_count = len(self._n_walls)
        if self.ekf is not None and not self.new_wall and getattr(self.ekf, 'sig_n', 99) < 8.0:
            self._n_walls.append(self.ekf.n)     # this wall's learned slip (filter converged)
        self._mark = len(self.cur['pts'])
        self._wid += 1

    def _tmin(self):
        """Robot time in minutes from the frame counter (50 Hz; the sim runs faster than the wall clock)."""
        try:
            return float(self.bot._frame()['frame']) * 0.02 / 60.0
        except Exception:
            return time.monotonic() / 60.0

    def gyro_drift(self):
        """Gyro heading drift (deg/min) from the A/P wall directions: one constant per wall + one rate,
        least squares over the walls with >= 2 readings. 0.0 until DRIFT_MIN_WALLS such walls."""
        n = {}
        for _, w, _y in self._apy:
            n[w] = n.get(w, 0) + 1
        walls = sorted(w for w, k in n.items() if k >= 2)
        if len(walls) < DRIFT_MIN_WALLS:
            return 0.0
        obs = [o for o in self._apy if o[1] in walls]
        wi = {w: i for i, w in enumerate(walls)}
        m = len(walls) + 1
        # normal equations of y = c_wall + r * t
        A = [[0.0] * m for _ in range(m)]
        b = [0.0] * m
        for t, w, y in obs:
            row = [0.0] * m
            row[wi[w]] = 1.0
            row[-1] = t
            for i in range(m):
                b[i] += row[i] * y
                for j in range(m):
                    A[i][j] += row[i] * row[j]
        try:
            sol = _solve(A, b)
        except ZeroDivisionError:
            return 0.0
        r = sol[-1]
        return r if abs(r) <= DRIFT_MAX else 0.0

    def wall_dir(self, wid):
        """Drift-corrected direction of wall `wid` (gyro frame at t = 0), or None without an A/P on it."""
        obs = [(t, y) for t, w, y in self._apy if w == wid]
        if not obs:
            return None
        r = self.gyro_drift()
        return sum(y - r * t for t, y in obs) / len(obs)

    def loop_closed(self):
        if len(self.corners) < 3:
            return False
        c1, cn = self.corners[0], self.corners[-1]
        total = sum(c['corner_deg'] for c in self.corners[1:])   # turns AFTER corner 1 up to here
        per = sum(math.dist(*pair) for pair in zip(
            [(c['x'], c['y']) for c in self.corners[:-1]], [(c['x'], c['y']) for c in self.corners[1:]])
            if None not in pair[0] and None not in pair[1])
        near = None
        if c1['x'] is not None and cn['x'] is not None:
            near = math.dist((c1['x'], c1['y']), (cn['x'], cn['y']))
        ok_sum = abs(abs(total) - 360.0) <= LOOP_TOL
        # Sean, Dec 15: also the gyro heading itself (drift-corrected), this wall vs wall 1
        h1, hn = self.wall_dir(1), self.wall_dir(self._wid)
        if hn is None and h1 is not None:
            hn = self.bot.yaw() - self.gyro_drift() * self._tmin()
        gyro = (hn - h1) if (h1 is not None and hn is not None) else None
        ok_gyro = gyro is not None and abs(abs(gyro) - 360.0) <= LOOP_GYRO_TOL and gyro * total > 0
        ok_turn = ok_sum or ok_gyro
        ok_winding = False
        if getattr(self.bot, 'yaw_reference_frame', None) is not None:
            winding = self.wall_yaw - self.walls[1]['yaw']
            rate = self.wall_drift_rate()
            if rate is not None and self._first_return_heading is not None:
                minute, direction = self.raw_wall_direction(self.wall_yaw)
                t0, heading0 = self._first_return_heading
                winding = direction - heading0 - rate * (minute - t0)
            tolerance = min(12.0, max(5.0, abs(c1['corner_deg']) * 0.40))
            if getattr(self, '_first_return_heading', None) is not None and abs(c1['corner_deg']) < 45:
                # Each contact already carries the continuous, bias-corrected gyro heading.
                local = self._straight_chain.winding(self._wid, 0.0) if self._opening_rate is not None else None
                if local is not None:
                    winding = local
                    self.log(ev='local_wall_winding', angle=round(local,2))
            self.log(ev='winding_check', winding=round(winding, 2), tolerance=round(tolerance, 2))
            ok_winding = abs(abs(winding) - 360.0) <= tolerance
            ok_turn = ok_turn and ok_winding
        ok_type = cn['kind'] == c1['kind'] and abs(cn['corner_deg'] - c1['corner_deg']) <= MATCH_DEG
        # the dead-reckoned corners drift with the gyro too (lap 7: the right corner was 192 cm from
        # corner 1, 0.24 of the perimeter): a drift-corrected 360 lets the position check be looser
        frac = CLOSE_FRAC_GYRO if ok_gyro else CLOSE_FRAC
        ok_pos = near is not None and near <= max(CLOSE_MIN, frac * per)
        if (not ok_type and getattr(self, '_opening_contact_turn', None) is not None
                and ok_turn and ok_pos and ok_gyro and ok_winding
                and cn['kind'] == c1['kind']
                and abs(self._latest_contact_turn - self._opening_contact_turn) <= MATCH_DEG):
            ok_type = True
            self.log(ev='closing_contact_turn_match', opening=self._opening_contact_turn,
                     returning=self._latest_contact_turn)
        if ok_turn or (near is not None and near < CLOSE_MIN) or gyro is not None:
            self.log(ev='loop_check', total=round(total, 1), near=round(near) if near is not None else None,
                     per=round(per), ok_turn=int(ok_turn), ok_type=int(ok_type), ok_pos=int(ok_pos),
                     gyro=round(gyro, 1) if gyro is not None else None, drift=round(self.gyro_drift(), 3))
        if ok_turn and ok_type and ok_pos:
            self.closed = True
            self.kind = 'ROOM' if total < 0 else 'ISLAND'
            print(f'  ==> LOOP CLOSED at corner {len(self.corners)}: turns {total:+.1f} deg -> {self.kind}, '
                  f'{near / 10:.0f} cm from corner 1 (perimeter {per / 10:.0f} cm)')
            return True
        return False

    def measure_height(self):
        h = self.bot.wall_height()
        self.cur['height'] = dict(lo=h['lo'], hi=h['hi'], limit=h['limit'])
        txt = (f"{h['lo']}..{h['hi']} mm" if h['hi'] is not None else
               f"> {h['lo']} mm" + (f" (could not try {h['limit']})" if h['limit'] else ''))
        self.log(ev='height', lo=h['lo'], hi=h['hi'], limit=h['limit'])
        print(f'  wall {self.cur["n"]} height: {txt}')
        self.last_gap = None                    # the high probes slide the body: measure again
        r = self.side()
        self._keep_side_reading(r)

    def aim_left_probe(self, target):
        """Turn toward a probing stance, and stop rotating if the gyro shows a stall."""
        # Measure remaining turn after each command. A commanded angle does not
        # place the probe at the requested bearing on a slippery or blocked floor.
        for _ in range(math.ceil(180 / TURN_STEP) + 2):
            before = self.bot.yaw()
            remaining = x9_close.wrap(target - before)
            if abs(remaining) <= TURN_OK:
                return True
            command = max(-TURN_STEP, min(TURN_STEP, remaining))
            self.bot.turn(command)
            achieved = x9_close.wrap(self.bot.yaw() - before)
            if abs(x9_close.wrap(target - self.bot.yaw())) <= TURN_OK:
                return True
            if achieved * math.copysign(1.0, command) < min(TURN_OK, abs(command) / 2):
                self.log(ev='turn_stalled', commanded=round(command, 1), achieved=round(achieved, 1))
                break
        return False

    def acquire_right_front_face(self, incoming, point, chord=None):
        """Place the left probe opposite the blocked toe, then measure the actual face."""
        dx, dy = point[0] - self.pose[0], point[1] - self.pose[1]
        target = math.degrees(math.atan2(dy, dx)) - 90.0 if chord is None else chord
        self.log(ev='turn_probe_bearing', relative=round(x9_close.wrap(target - incoming), 1))
        if not self.aim_left_probe(target):
            return None
        count = len(self.cur['pts'])
        times = len(self._apy)
        for attempt in range(2):
            middle = self.bot.probe('L')
            if attempt == 0 and middle['contact']:
                gap = middle['gap']
                if abs(gap - self.a.gap) > self.a.gap_tol:
                    # Recenter using the *new* measured clearance. The old front
                    # point includes turn translation and cannot authorize a shuffle.
                    self.strafe(max(-self.a.seek, min(self.a.seek, gap - self.a.gap)))
            line = self.sample_side_line()
            if line is not None:
                heading, offset = self._trial_line(line, [point])
                corner = x9_close.wrap(heading - incoming)
                self.log(ev='right_to_side_check', corner=round(corner, 1), error_mm=round(offset, 1))
                if -155 <= corner <= -CORNER_RANGE[0]:
                    if offset <= SHALLOW_LINE_MM:
                        self.log(ev='right_to_side_face', corner=round(corner, 1), error_mm=round(offset, 1))
                        return line
                    # Open-loop translations during the turn can displace the
                    # old front point. Independently repeat the outgoing line
                    # at its measured tangent before dropping incompatible points.
                    del self.cur['pts'][count:]
                    del self._apy[times:]
                    if self.aim_left_probe(heading):
                        checked = self.sample_side_line()
                        if checked is not None:
                            confirmed, _ = self._trial_line(checked, [])
                            if abs(x9_close.wrap(confirmed - heading)) <= TURN_CONFIRM_DIR:
                                self.pending = [p for p in self.pending
                                                if self._trial_line(checked, [p])[1] <= SHALLOW_LINE_MM]
                                self.log(ev='right_to_side_repeat', corner=round(corner, 1),
                                         front_error_mm=round(offset, 1))
                                return checked
                    break
            del self.cur['pts'][count:]
            del self._apy[times:]
            if attempt == 0:
                # One offset contact can place the middle probe on a finite
                # face. Aim at that fresh measured point rather than rescan.
                ga, gp = self.bot.last_ap_gaps
                if (ga is None) == (gp is None):
                    break
                fore = PROBE_DX if ga is not None else -PROBE_DX
                side = self.side_toe_y + (ga if ga is not None else gp)
                shift = math.degrees(math.atan2(side, fore)) - 90.0
                if not self.aim_left_probe(self.bot.yaw() + shift):
                    break
        return None

    def concave(self, fgap, first=-TURN_STEP, *, front_hint=None):
        yaw_old = self.wall_yaw
        right_block, self._right_block = self._right_block, None
        chord, self._front_chord = self._front_chord, None
        if chord is not None and not self._turn_retries:
            # Smooth a normal turn using the regular side measurements. Save
            # chord-guided placement for the next independently blocked stop.
            right_block = None
        front = x8.L1_X + fgap
        back = self.a.turn_room - front
        if back > 0:
            self.walk(-back)
        self._trial_slip_count = len(self._n_walls)
        self.mark()
        self.wall_yaw = None
        self.new_heading()
        if self.toe_contacts and self._turn_retries:
            first = max(first, -SHALLOW_SINGLE_START)
        if right_block is None or not self._turn_retries:
            w = self.stepped_turn(yaw_old, first=first, max_turn=155.0 if self.toe_contacts else TURN_MAX,
                                  front_hint=front_hint)
        else:
            w = None
        if w is None and right_block is not None and self.paired_front:
            # After an unsuccessful sweep keep its angular progress. On a return
            # to this unresolved obstruction go straight to the probing stance.
            w = self.acquire_right_front_face(yaw_old, right_block, chord)
        if not self.toe_contacts:
            return self.settle('concave', yaw_old, w)
        if w is not None:
            angle = -x9_close.wrap(self.bot.yaw() + w['deg'] - yaw_old)
            if CORNER_RANGE[1] < angle <= 155.0:
                verified = self.sample_side_line()
                if verified is not None and abs(verified['deg'] - w['deg']) <= TURN_CONFIRM_DIR:
                    return self.settle('concave', yaw_old, verified)
            elif CORNER_RANGE[0] <= angle <= CORNER_RANGE[1]:
                return self.settle('concave', yaw_old, w)
        if right_block is not None:
            restored = self.aim_left_probe(yaw_old)
        else:
            self._turn_in_steps(x9_close.wrap(yaw_old - self.bot.yaw()))
            restored = True
        self.cancel_turn()
        self.wall_yaw = yaw_old
        if not restored:
            self.log(ev='lap_stop', reason='turn_recovery_heading_unconfirmed')
            return False
        if self._turn_retries >= TURN_RECOVERY_TRIES:
            self.log(ev='lap_stop', reason='corner_recovery_exhausted')
            return False
        self._turn_retries += 1
        self.dist = max(0.0, self.dist - self.walk(-TURN_RECOVERY_DIST))
        self.need_align = True
        self._heading_check = True
        self.log(ev='corner_recovery', attempt=self._turn_retries)
        return True

    def measure_retry_face(self, w, front_hint):
        """Verify a still-oblique face before a parallelizing turn can put it out of reach."""
        ga, gp = self.bot.last_ap_gaps
        if ga is None or gp is None or min(ga, gp) <= TURN_NEAR:
            return None
        latest = math.degrees(math.atan2(ga - gp, 2 * PROBE_DX))
        if abs(latest - w['deg']) > TURN_CONFIRM_DIR:
            return None
        _, front_error = self._trial_line(w, [front_hint])
        if front_error > SHALLOW_LINE_MM:
            return None
        lp = self.bot.probe('L')
        if not lp['contact'] or abs(lp['gap'] - (ga + gp) / 2) > TURN_LINE:
            return None
        self._point(0.0, lp['gap'], 'L')
        self.log(ev='turn_line', gap_l=round(lp['gap'], 1), off=round(lp['gap'] - (ga + gp) / 2, 1))
        self.log(ev='turn_retry_face', angle=round(latest, 1), gap_l=round(lp['gap'], 1),
                 front_error_mm=round(front_error, 1))
        return dict(deg=latest, gap=lp['gap'])

    def stepped_turn(self, yaw_old, first, max_turn=TURN_MAX, expected=None, *, front_hint=None):
        """Concave corner turn (Dec 13): turn `first`, then A/P after every step of at most TURN_STEP.
        A reading that still matches the OLD wall (corner under CORNER_RANGE[0]) or a miss -> one more
        step right; a reading of the new wall -> turn by it (at most TURN_STEP) until parallel (A/P within
        AP_CONFIRM). Returns that last A/P as dict(deg, gap), or None (then settle searches as before).
        Dec 14 lap 6: a correct parallel A/P (-91.3 deg) was vetoed because L read 23 mm deeper (a notch in
        the wall), the turn went on, overturned, and the misses were taken for "not round yet" (-162 deg).
        Now: a miss after a parallel A/P that L vetoed turns BACK to that reading instead of further on; there, or at any corner >= TURN_LINE_CORNER, a parallel A/P is accepted even if L disagrees
        (turn_accept_l_disagree); a blind
        step is checked against max_turn before turning."""
        step = first
        best = None                              # (|deg|, turned, w) of the new-wall reading closest to parallel
        returned = False
        blind = False                            # the next step is a blind one (after a miss / old-wall reading)
        backed = 0.0                             # mm strafed away from the new wall (turn_backoff)
        confirm_tried = False                    # Dec 15: one step-and-measure-again per turn
        seeked = 0.0                             # mm strafed toward the new wall after A/P misses
        line_seeked = False
        toe_contacts = getattr(self, 'toe_contacts', False)
        # Only a confirmed straight-ahead toe recorded before this turn can
        # corroborate the outgoing side line. An isolated guard hit has no point.
        lateral_heading = None
        for i in range(TURN_ITERS + 3):
            prior_heading, lateral_heading = lateral_heading, None
            if step:
                cur = x9_close.wrap(self.bot.yaw() - yaw_old)
                if toe_contacts and abs(cur + step) > max_turn:
                    remaining = math.copysign(max_turn, cur + step) - cur
                    if remaining * step <= 0 or abs(remaining) < 2.0:
                        break
                    step = math.copysign(min(abs(remaining), abs(step)), step)
                elif step < 0.0 and (blind or expected is not None) and abs(cur + step) > max_turn:
                    break
                blind = False
                self.bot.turn(step)
                if toe_contacts and abs(step) >= 2 * TURN_OK:
                    achieved = x9_close.wrap(self.bot.yaw() - yaw_old - cur)
                    if achieved * math.copysign(1.0, step) < TURN_OK:
                        self.log(ev='turn_stalled', commanded=round(step, 1), achieved=round(achieved, 1))
                        break
            turned = x9_close.wrap(self.bot.yaw() - yaw_old)
            n0 = len(self.cur['pts'])
            w = self.bot.wall_angle(None)
            if w is None:
                del self.cur['pts'][n0:]
                if toe_contacts:
                    a_hit, p_hit = self.bot.last_ap
                    self.log(ev='turn_step', turned=round(turned, 1), angle=None, a=int(a_hit), p=int(p_hit))
                else:
                    self.log(ev='turn_step', turned=round(turned, 1), angle=None)
                if (best is not None and best[0] <= TURN_OK and not returned
                        and abs(x9_close.wrap(best[1] + best[2]['deg'])) >= TURN_LINE_CORNER):
                    # had a parallel A/P (vetoed by L) and then overturned past the new wall: go back to it
                    back = x9_close.wrap(best[1] + best[2]['deg'] - turned)
                    self.log(ev='turn_back_to_best', to=round(best[1] + best[2]['deg'], 1), step=round(back, 1))
                    returned = True
                    step = back
                    continue
                if toe_contacts:
                    # A single hit, or an early double miss, can occur while the probe
                    # points into the corner. Turn first; one late double miss may
                    # justify a small sideways search, followed by another A/P.
                    seek = (min(self.a.seek, TOE_TURN_SEEK_STEP)
                            if -turned >= TOE_TURN_SEEK_FROM and not (a_hit or p_hit) and seeked == 0.0 else 0.0)
                else:
                    seek = self.a.seek if abs(turned) >= TURN_SEEK_FROM and seeked < TURN_SEEK_MAX else 0.0
                if seek > 0.0:
                    moved = self.strafe(seek)
                    seeked += seek if toe_contacts else moved
                    self.log(ev='turn_seek', turned=round(turned, 1), strafed=round(seeked))
                    step = 0.0
                    continue
                if abs(turned) >= max_turn:
                    break
                step, blind = -TURN_STEP, True
                continue
            if min(w['gap_a'], w['gap_p']) <= TURN_NEAR and backed < TURN_BACKOFF_MAX:
                # Dec 15 (sim, no turn-shift compensation): at a 45 deg corner the turn left P against the new
                # wall; the clipped readings sent the turn back and forth until it gave up at -112. A toe this
                # close says little: step away from the wall and measure again (no turn).
                del self.cur['pts'][n0:]
                self.log(ev='turn_backoff', turned=round(turned, 1), gap_a=round(w['gap_a'], 1),
                         gap_p=round(w['gap_p'], 1))
                backed += abs(self.strafe(-AP_BACKOFF))
                step = 0.0
                continue
            corner = x9_close.wrap(turned + w['deg'])
            self.log(ev='turn_step', turned=round(turned, 1), angle=round(w['deg'], 1), corner=round(corner, 1),
                     gap_a=round(w['gap_a'], 1), gap_p=round(w['gap_p'], 1))
            if abs(corner) < CORNER_RANGE[0]:    # still the wall we came along
                del self.cur['pts'][n0:]
                if abs(turned) >= max_turn:
                    break
                step, blind = -TURN_STEP, True
                continue
            if best is None or abs(w['deg']) < best[0]:
                best = (abs(w['deg']), turned, w)
            nearby = (expected is not None and abs(x9_close.wrap(corner - expected)) <= SHALLOW_AGREE_DEG
                      and abs(w['deg']) <= HEADING_CORNER_DEG)
            if (toe_contacts and expected is None and getattr(self, '_turn_retries', 0)
                    and TURN_LINE_CORNER <= -corner <= CORNER_RANGE[1]
                    and TURN_OK < abs(w['deg']) <= HEADING_CORNER_DEG and not w.get('provisional')):
                # Two successive A/P pairs on the oblique face can push the body
                # away. Catch that measured retreat before turning out of reach.
                ga, gp = self.bot.last_ap_gaps
                if (not line_seeked and ga is not None and gp is not None
                        and min(w['gap_a'], w['gap_p']) > TURN_LINE_FAR
                        and min(ga - w['gap_a'], gp - w['gap_p']) >= CONTACT_SIGMA / 2):
                    del self.cur['pts'][n0:]
                    # The final pair describes the clearance after both
                    # strokes. Keep a tracking gap even under full traction.
                    clearance = max(TURN_NEAR + CONTACT_SIGMA, self.a.gap - self.a.gap_tol)
                    approach = min(1.5 * x8.STRAFE_MAX, max(0., min(ga, gp) - clearance))
                    moved = self.strafe(approach) if approach else 0.
                    line_seeked = True
                    self.log(ev='turn_retry_recenter', command_mm=round(approach, 1),
                             predicted_mm=round(moved, 1))
                    step = 0.0
                    continue
                face = self.measure_retry_face(w, front_hint) if front_hint else None
                if face is not None:
                    return face
            if abs(w['deg']) <= TURN_OK or nearby:
                lp = self.bot.probe('L')
                mid = (w['gap_a'] + w['gap_p']) / 2
                off = lp['gap'] - mid if lp['contact'] else None
                self.log(ev='turn_line', gap_l=round(lp['gap'], 1) if lp['contact'] else None,
                         off=round(off, 1) if off is not None else None)
                if off is not None and abs(off) <= TURN_LINE:
                    self._point(0.0, lp['gap'], 'L')
                    return dict(deg=w['deg'], gap=mid)
                supported = False
                if (toe_contacts and expected is None and front_hint and not w.get('provisional')
                        and TURN_LINE_CORNER <= -corner <= max_turn and abs(w['deg']) <= TURN_OK
                        and (off is None or abs(off) <= TURN_REPEAT_L_TOL)):
                    _, front_error = self._trial_line(w, [front_hint])
                    supported = front_error <= SHALLOW_LINE_MM
                if prior_heading is not None and supported:
                    change = abs(x9_close.wrap(yaw_old + corner - prior_heading))
                    if change <= TURN_CONFIRM_DIR:
                        self.log(ev='turn_line_repeat', corner=round(corner, 1), change=round(change, 1),
                                 front_error_mm=round(front_error, 1), front_frame=front_hint[3]['probe_frame'])
                        return dict(deg=w['deg'], gap=mid)
                if toe_contacts and not line_seeked and min(w['gap_a'], w['gap_p']) > TURN_LINE_FAR:
                    del self.cur['pts'][n0:]
                    moved = self.strafe(TURN_LINE_SEEK)
                    # The first stop needs a middle toe and a completed lateral
                    # command. Compare only the next A/P; odometry alone cannot
                    # establish the face or certify the physical displacement.
                    if supported and off is not None and moved >= CONTACT_SIGMA:
                        lateral_heading = yaw_old + corner
                    line_seeked = True
                    self.log(ev='turn_line_seek', turned=round(turned, 1), distance=TURN_LINE_SEEK,
                             predicted_mm=round(moved, 1))
                    step = 0.0
                    continue
                if returned:
                    self.log(ev='turn_accept_l_disagree', off=round(off, 1) if off is not None else None,
                             corner=round(corner, 1))
                    return dict(deg=w['deg'], gap=mid)
                if abs(corner) >= TURN_LINE_CORNER and not confirm_tried:
                    # L disagrees with a parallel A/P. Lap 6: L was in the notch of wall D and the A/P right;
                    # lap 9 (Dec 15): the A/P was 15 deg wrong at the same spot and accepting it bent the map.
                    # Neither alone decides: step along the new wall and measure A/P + L again. Two A/P that
                    # give the same wall direction (gyro + A/P), or A/P and L agreeing, are accepted.
                    confirm_tried = True
                    dir1 = self.bot.yaw() + w['deg']
                    del self.cur['pts'][n0:]
                    walked, fg = self.walk_watching(self.a.step)
                    n0 = len(self.cur['pts'])
                    w2 = self.bot.wall_angle(None)
                    if w2 is not None:
                        lp2 = self.bot.probe('L')
                        mid2 = (w2['gap_a'] + w2['gap_p']) / 2
                        off2 = lp2['gap'] - mid2 if lp2['contact'] else None
                        d = x9_close.wrap(self.bot.yaw() + w2['deg'] - dir1)
                        self.log(ev='turn_confirm', walked=round(walked), angle=round(w2['deg'], 1),
                                 off=round(off2, 1) if off2 is not None else None, change=round(d, 1))
                        if abs(w2['deg']) <= TURN_OK and (abs(d) <= TURN_CONFIRM_DIR
                                                          or (off2 is not None and abs(off2) <= TURN_LINE)):
                            if off2 is not None and abs(off2) <= TURN_LINE:
                                self._point(0.0, lp2['gap'], 'L')
                            return dict(deg=w2['deg'], gap=mid2)
                        del self.cur['pts'][n0:]
                        step = max(-TURN_STEP, min(TURN_STEP, w2['deg']))
                        continue
                    step, blind = -TURN_MIXED_STEP, False
                    continue
                del self.cur['pts'][n0:]
                step = -TURN_MIXED_STEP          # A and P on two walls: not round the corner yet
                continue
            del self.cur['pts'][n0:]
            step = max(-TURN_STEP, min(TURN_STEP, w['deg']))
        self.log(ev='turn_step_gave_up', turned=round(x9_close.wrap(self.bot.yaw() - yaw_old), 1))
        return None

    def _turn_in_steps(self, deg):
        rem = deg
        while abs(rem) > 0.5:
            st = max(-TURN_STEP, min(TURN_STEP, rem))
            self.bot.turn(st)
            rem -= st

    def shallow(self, f):
        """The G probe touched a wall ahead-LEFT: a shallow concave corner. A second G probe with the bend
        30 mm further back gives a second point; the line through the two is the new wall's direction.
        Turn by it (steps of at most TURN_STEP), walk SHALLOW_WALK along it so A and P are both past the
        corner, then the stepped turn's A/P settles it. No corner calibration here: neither the front nor
        the rear leg has a wall to probe along at a shallow corner."""
        yaw_old = self.wall_yaw if self.wall_yaw is not None else self.bot.yaw()
        q1 = self.pending[-1]
        if f['ext'] <= x8.G_FWD + G_BEND_AHEAD:
            # touched within a few mm past the bend: the wall is (almost) straight ahead, a normal corner
            self.log(ev='shallow_bend_ahead', ext=f['ext'])
            return self.concave(self.front_distance(f) if self.toe_contacts else x8.front_gap(x8.G_FWD))
        g2 = self.front_g(x8.G_FWD2)
        theta = None
        if g2['contact'] and not g2.get('left'):
            self.log(ev='shallow_ahead', ext=g2['ext'])     # the wall is straight ahead after all
            if self.toe_contacts:
                self.pending[:] = self.pending[-1:]
            return self.concave(self.front_distance(g2))
        if g2['contact']:
            q2 = self.pending[-1]
            theta = x9_close.wrap(math.degrees(math.atan2(q1[1] - q2[1], q1[0] - q2[0])) - yaw_old)
        self.log(ev='shallow', theta=round(theta, 1) if theta is not None else None,
                 q1=(round(q1[0]), round(q1[1])))
        if theta is None or -theta > SHALLOW_CHECK_AHEAD:
            # Dec 12 (F->G, J->A): the second G probe missed, the shallow path turned anyway and the walk met
            # a wall straight ahead at once: a normal corner that lost its calibration. Look straight first.
            # Dec 13 sim: also when the two G points give a steepish angle (a 90 deg wall touched near the bend)
            f3 = self.bot.probe('F', max_mm=x8.FRONT_MAX, lift_mm=x8.FRONT_LIFT, v_fast=x8.FRONT_V,
                                slow_from=x8.FRONT_MAX)
            if f3['contact']:
                f4 = self.bot.probe('F', max_mm=min(95.0, f3['ext'] + 15), lift_mm=x8.FRONT_LIFT)
                if f4['contact']:
                    self.log(ev='shallow_front_ahead', ext=f4['ext'])
                    if self.toe_contacts:
                        self.pending.clear()
                        self._front_point(f4)
                    return self.concave(self.front_distance(f4))
        if theta is not None and -theta > SHALLOW_STEEP:
            self.log(ev='shallow_steep', theta=round(theta, 1))
            self._ignore_left = True             # a normal corner ahead: the straight probe will meet it
            if self.toe_contacts:
                self.pending.clear()
            return True
        if self.toe_contacts:
            hints = [q1, self.pending[-1]] if g2['contact'] else [q1]
            return self.try_shallow(yaw_old, theta, SHALLOW_WALK, hints)
        if theta is None or not SHALLOW_MIN <= -theta <= SHALLOW_MAX:
            theta = -TURN_STEP
        self.mark()
        self.wall_yaw = None
        self.new_heading()
        self._shallow = True
        self._turn_in_steps(theta)
        walked, fg = self.walk_watching(SHALLOW_WALK)
        self.log(ev='shallow_walk', walked=round(walked), front=round(fg, 1) if fg is not None else None)
        # Dec 15 lap 10 (C->D, a 90 deg corner taken for shallow): after the 30 deg turn the wall was 28 mm
        # straight ahead (walked 0), and the shallow limit of 60 deg made the stepped turn give up at -32.
        # A wall ahead right after the shallow turn = a normal corner: allow the full turn.
        if fg is not None:
            self.log(ev='shallow_is_corner', walked=round(walked), front=round(fg, 1))
        w = self.stepped_turn(yaw_old, first=0.0, max_turn=TURN_MAX if fg is not None else SHALLOW_TURN_MAX)
        return self.settle('concave', yaw_old, w)

    def cancel_turn(self):
        """Discard tentative line observations and keep the old wall active."""
        self._take_settle_points()
        self.pending.clear()
        self._apy = [reading for reading in self._apy if reading[1] != self._wid]
        self._straight_chain.discard(self._wid)
        self._wid -= 1
        # mark() may have saved the old wall's learned slip; preserve only one
        # entry for a successful transition.
        del self._n_walls[self._trial_slip_count:]

    def _trial_line(self, w, hints):
        yaw = self.bot.yaw()
        heading = yaw + w['deg']
        nx, ny = x9_close.unit(heading + 90.0)
        gap = w['gap'] if 'gap' in w else (w['gap_a'] + w['gap_p']) / 2.0
        p = self._body_to_world(0.0, self.side_toe_y + gap, yaw)
        offset = nx * p[0] + ny * p[1]
        error = max((abs(nx * q[0] + ny * q[1] - offset) for q in hints), default=0.0)
        return heading, error

    def early_shallow_line(self, target, hints):
        """After one probe spacing, a short face may already support both side samples."""
        start = len(self.cur['pts'])
        nangles = len(self._apy)
        walked, front = self.walk_watching(PROBE_DX)
        if front is None and walked >= PROBE_DX - 2:
            w = self.sample_side_line()
            if w is not None:
                heading, offset = self._trial_line(w,hints)
                if abs(x9_close.wrap(heading-target)) <= AP_CONFIRM and offset <= SHALLOW_LINE_MM:
                    moved, front = self.walk_watching(SHALLOW_VERIFY_STEP)
                    walked += moved
                    if moved >= SHALLOW_VERIFY_STEP - 2:
                        second = self.sample_side_line()
                        if second is not None:
                            check, off = self._trial_line(second,hints)
                            if abs(x9_close.wrap(check-heading)) <= AP_CONFIRM and off <= SHALLOW_LINE_MM:
                                self.log(ev='shallow_early_confirm', advance=round(walked,1))
                                return walked, front, second
        del self.cur['pts'][start:]
        del self._apy[nangles:]
        return walked, front, None

    def try_shallow(self, yaw_old, theta, distance, hints):
        """A G or side candidate may turn and test a line before changing the map."""
        self._trial_slip_count = len(self._n_walls)
        self.mark()
        self.wall_yaw = None
        self.new_heading()
        two_point = theta is not None and SHALLOW_MIN <= -theta <= SHALLOW_MAX
        initial = theta if two_point else -SHALLOW_SINGLE_START
        if not two_point:
            distance = min(distance, SHALLOW_WALK / 2)
        self._turn_in_steps(initial)
        approach_yaw = self.bot.yaw()
        walked, front = 0.0, None
        if two_point and len(hints) >= 2 and distance >= PROBE_DX + SHALLOW_VERIFY_STEP:
            walked, front, verified = self.early_shallow_line(yaw_old+initial,hints)
            if verified is not None:
                self.pending[:] = hints
                self._shallow = True
                return self.settle('concave', yaw_old, verified)
        if front is None and distance-walked > 1.0:
            more, front = self.walk_watching(distance-walked)
            walked += more
        self.log(ev='shallow_walk', walked=round(walked), front=round(front, 1) if front is not None else None)
        w = self.stepped_turn(yaw_old, first=0.0, max_turn=SHALLOW_TURN_MAX, expected=initial)
        if w is None and not two_point:
            self._turn_in_steps(x9_close.wrap(approach_yaw - self.bot.yaw()))
            w = self.wall_angle_any(allow_blind_seek=False)
        accepted = False
        advance = 0.0
        if w is not None:
            heading, error = self._trial_line(w, hints)
            corner = x9_close.wrap(heading - yaw_old)
            direction_ok = (abs(x9_close.wrap(corner - theta)) <= SHALLOW_AGREE_DEG if two_point
                            else -SHALLOW_STEEP <= corner <= -CORNER_RANGE[0])
            # With one G hit, a before/after offset also includes unobserved
            # translation in the turn. Confirm such a candidate with local
            # line observations, not with the commanded global offset.
            agrees = direction_ok and (not two_point or error <= SHALLOW_LINE_MM)
            self.log(ev='shallow_line', corner=round(corner, 1), error=round(error, 1), agrees=bool(agrees))
            if agrees:
                if front is not None and two_point:
                    accepted = True
                else:
                    verify_yaw = self.bot.yaw()
                    advance, blocked = self.walk_watching(SHALLOW_VERIFY_STEP)
                    if advance < 1.0 and blocked is not None and walked >= SHALLOW_VERIFY_STEP:
                        # Reuse part of the just-traversed approach if a short
                        # next wall blocks a forward confirmation step.
                        advance = -self.walk(-SHALLOW_VERIFY_STEP)
                    w2 = self.sample_side_line() if abs(advance) > 1.0 else None
                    if w2 is not None:
                        check, check_error = self._trial_line(w2, hints)
                        accepted = (abs(x9_close.wrap(check - heading)) <= AP_CONFIRM
                                    and (not two_point or check_error <= SHALLOW_LINE_MM))
                        if accepted:
                            w = w2
                    self.log(ev='shallow_verify', walked=round(advance), accepted=bool(accepted))
        if accepted:
            self.pending[:] = hints
            self._shallow = True
            return self.settle('concave', yaw_old, w)

        # Undo the tentative approach before trying to find the old wall again.
        # A physical back-off from a wall is deliberately kept as clearance.
        if abs(advance) > 1.0:
            self._turn_in_steps(x9_close.wrap(verify_yaw - self.bot.yaw()))
            if advance < 0 and self.paired_front:
                returned, blocked = self.walk_watching(-advance)
                if blocked is not None or returned < -advance - 1.0:
                    self._stop_probe_recovery('shallow_return_blocked')
            else:
                self.walk(-advance)
        if walked > 1.0:
            self._turn_in_steps(x9_close.wrap(approach_yaw - self.bot.yaw()))
            self.walk(-walked)
        self._turn_in_steps(x9_close.wrap(yaw_old - self.bot.yaw()))
        self.cancel_turn()
        self.wall_yaw = yaw_old
        self.new_wall = True
        self.need_align = True
        self._shallow_retry_at = self.k + SHALLOW_RETRY_PASSES
        self.log(ev='shallow_rollback', trial=round(initial, 1), walked=round(walked + advance),
                 heading_error=round(x9_close.wrap(self.bot.yaw() - yaw_old), 1))
        return True

    def shallow_signal(self, r, z):
        """x8 ekf_step hook: the side gap came in far inside the prediction -> maybe a shallow corner the
        G probe missed. True stops the step (the main loop then calls shallow_side)."""
        if r < SHALLOW_R and getattr(self.a, 'front_probe', 'F') == 'G':
            self.log(ev='shallow_side', r=round(r, 1), gap=round(z, 1))
            self._side_gap = z
            return True
        return False

    def shallow_side(self):
        """Second corner signal: L2 already sees a wall closing in. L (x = 0) and A (x = +60) are both past
        the corner, so their angle is the new wall's. Under SHALLOW_MIN: not a corner (slip), go on."""
        yaw_old = self.wall_yaw if self.wall_yaw is not None else self.bot.yaw()
        z = self._side_gap
        a = self.bot.probe('A')
        if not a['contact']:
            self.log(ev='shallow_side_no', a=None)
            self.keep_gap(z)
            return True
        deg = math.degrees(math.atan2(a['gap'] - z, PROBE_DX))
        self.log(ev='shallow_side_angle', angle=round(deg, 1), gap_a=round(a['gap'], 1), gap_l=round(z, 1))
        if deg > -SHALLOW_SIDE_MIN or min(a['gap'], z) <= AP_TOUCH:   # touching readings say nothing
            self.keep_gap(z)                     # not closing in steeply enough: slip, carry on
            return True
        if self.toe_contacts:
            if self.k < self._shallow_retry_at:
                self.keep_gap(z)
                return True
            return self.try_shallow(yaw_old, deg, SHALLOW_WALK / 2, [])
        self.mark()
        self.wall_yaw = None
        self.new_heading()
        self._shallow = True
        self._turn_in_steps(deg)
        walked, fg = self.walk_watching(SHALLOW_WALK / 2)
        self.log(ev='shallow_walk', walked=round(walked), front=round(fg, 1) if fg is not None else None)
        # Dec 15 lap 10 (C->D, a 90 deg corner taken for shallow): after the 30 deg turn the wall was 28 mm
        # straight ahead (walked 0), and the shallow limit of 60 deg made the stepped turn give up at -32.
        # A wall ahead right after the shallow turn = a normal corner: allow the full turn.
        if fg is not None:
            self.log(ev='shallow_is_corner', walked=round(walked), front=round(fg, 1))
        w = self.stepped_turn(yaw_old, first=0.0, max_turn=TURN_MAX if fg is not None else SHALLOW_TURN_MAX)
        return self.settle('concave', yaw_old, w)

    def confirm_enter_front_line(self, incoming, first):
        """Orient toward the measured face, then bring the rear side stroke past its endpoint."""
        origin = self.bot.yaw()
        side_hints = [first]
        bearings = []
        count = len(self.pending)
        if first[2] == 'G':
            second_probe = self.front_g(x8.G_FWD2)
            if second_probe.get('left'):
                second = self.pending[-1]
                side_hints.append(second)
                bearings.append(math.degrees(math.atan2(first[1]-second[1], first[0]-second[0])))
        # When the forward stroke meets the face head-on, its normal is
        # unknown. The earlier endpoint and the forward toe span the new wall.
        ends = [p for p in self.pending[:count] if p[2] == 'S']
        if ends and math.dist(ends[-1][:2], first[:2]) >= 2 * PROBE_DX:
            end = ends[-1]
            bearings.append(math.degrees(math.atan2(first[1]-end[1], first[0]-end[0])))
        tried = []
        try:
            for measured in bearings:
                turn = (measured-incoming) % 180
                target = incoming + turn
                if not HEADING_CORNER_DEG <= turn <= 155 or any(abs(turn-v)<10 for v in tried):
                    continue
                tried.append(turn)
                npts, nangles = len(self.cur['pts']), len(self._apy)
                self._turn_in_steps(x9_close.wrap(target - self.bot.yaw()))
                distance = 0.0
                # The triggering front toe can lie an entire front-to-rear
                # baseline ahead of P. A single A hit is useful progress.
                for attempt in range(8):
                    line = self.sample_side_line()
                    if line is not None:
                        check, off = self._trial_line(line,side_hints)
                        if abs(x9_close.wrap(check-target)) <= AP_CONFIRM and off <= SHIFT_MAX:
                            self.log(ev='enter_front_line', corner=round(turn,1), gap_error=round(off,1),
                                     advance=round(distance))
                            self.pending[:] = side_hints
                            return line
                    a_hit, p_hit = self.bot.last_ap
                    if attempt >= 2 and not a_hit and not p_hit:
                        break
                    if attempt == 7:
                        break
                    self._face_search = True
                    moved, blocked = self.walk_watching(PROBE_DX)
                    distance += moved
                    if blocked is not None or moved < 1:
                        break
                if distance > 1:
                    self.walk(-distance)
                self._turn_in_steps(x9_close.wrap(origin-self.bot.yaw()))
                del self.cur['pts'][npts:]
                del self._apy[nangles:]
                self.log(ev='enter_front_rejected', corner=round(turn,1), advance=round(distance))
            del self.pending[count:]
            return None
        finally:
            self._face_search = False

    def find_face_beyond_end(self, incoming):
        """Search the prospective wall in both along and cross-wall directions."""
        before = len(self.pending)
        distance, inward = 0.0, 0.0
        confirmed = None
        self._face_search = True
        try:
            for station in range(6):
                ahead = self.bot.probe('A')
                side = self.bot.probe('L')
                if not side['contact'] and not ahead['contact'] and station < 5:
                    # An empty A stroke can mean that the face is too far out
                    # to reach. Check L again after a small lateral command.
                    inward += self.strafe(min(self.a.seek, PROBE_DX / 2))
                    side = self.bot.probe('L')
                if side['contact']:
                    self.log(ev='enter_face', along=round(distance), across=round(inward),
                             gap=round(side['gap'], 1))
                    return side['gap'], None
                start = len(self.pending)
                moved, blocked = self.walk_watching(PROBE_DX)
                distance += moved
                if blocked is not None and len(self.pending) > start:
                    confirmed = self.confirm_enter_front_line(incoming, self.pending[-1])
                    if confirmed is not None:
                        self.log(ev='enter_obstacle_is_outgoing_wall', advance=round(distance, 1))
                        return None, confirmed
                if blocked is not None or moved < 1.0:
                    break
        finally:
            self._face_search = False
            if confirmed is None:
                del self.pending[before:]
        if distance > 1.0:
            self.walk(-distance)
        if abs(inward) > 1.0:
            self.strafe(-inward)
        return None, None

    def bracket_missing_end(self, *, stationary=False):
        """Recover a visible piece of the incoming wall after both end sweeps missed."""
        # Last side check was at most side_every commands ago. Allow one
        # extra toe spacing, bounded by travel already made on this wall.
        budget = 0.0 if stationary else min(max(0.0, self.dist), self.a.step * self.a.side_every + PROBE_DX)
        backed = 0.0
        while True:
            rear = self.bot.probe('P')
            if rear['contact']:
                fore = self.bot.probe('A')
                middle = self.bot.probe('L')
                if fore['contact'] and middle['contact']:
                    self.last_gap = middle['gap']
                    self.log(ev='end_old_face', back_mm=round(backed))
                    return None
                if not fore['contact'] and rear['gap'] > TURN_NEAR:
                    repeat = self.bot.probe('P')
                    if repeat['contact'] and abs(repeat['gap'] - rear['gap']) <= x8.G_REPEAT_TOL_MM:
                        # Repeatable P and missing A bound the endpoint to two
                        # toe spacings. L selects the front or rear half.
                        past = (-0.5 if middle['contact'] else 0.5) * PROBE_DX
                        self.log(ev='end_probe_bracket', past=round(past), back_mm=round(backed))
                        return past
            if budget < 1.0:
                break
            command = min(PROBE_DX / 2, budget)
            moved = self.walk(-command)
            self.dist = max(0.0, self.dist - moved)
            backed += moved
            budget -= command
            if moved < 1.0:
                break
        # Stay on the previously explored approach. A new alignment may
        # recover the original wall without adding a fictitious corner.
        self.log(ev='end_bracket_miss', back_mm=round(backed))
        return None

    def convex(self, extra=0.0):
        yaw_old = self.wall_yaw
        past = None
        if getattr(self, 'toe_contacts', False) and self.paired_front and getattr(self.bot, 'last_ap', None) == (False, True):
            # A missed ahead of the chassis while P touched behind. Confirm
            # the end interval now, before a search/backstep loses that stance.
            past = self.bracket_missing_end(stationary=True)
        if past is None:
            past = self.find_end()
        else:
            self._end_confirmed, self._end_point = True, None
        if past is None:
            self.log(ev='no_end')
            self.need_align = True
            return True
        if not getattr(self, '_end_confirmed', False):
            # Dec 18 (sim, ripple): L missed in mid-wall (slip carried the body out of reach) and both sweeps
            # touched nothing, so the run took a convex corner that was not there. An end the sweep did not
            # see: look for the wall sideways first; only if it is not there either is it a corner.
            moved = 0.0
            for k in range(2):
                moved += self.strafe(self.a.seek)
                r = self.side()
                if r['contact']:
                    self.log(ev='end_unconfirmed_wall', moved=round(moved), gap=round(r['gap'], 1))
                    self.last_gap = None
                    self._keep_side_reading(r)
                    if self.short_probes and yaw_old is not None:
                        # A sweep/backstep/strafe did not command a new heading.
                        # First try a quiet short L at the next stop. A repeated
                        # search in the same region warrants a new heading check.
                        last = self._side_seek_along
                        self.need_align = last is not None and self.dist - last < NO_PROGRESS_MM
                        self._side_seek_along = self.dist
                        self.side_witness_needed = True
                        self.log(ev='side_reacquired', recheck_heading=self.need_align)
                    else:
                        self.need_align = True
                    return True
            self.log(ev='end_unconfirmed', moved=round(moved))
            self.strafe(-moved)
            if self.toe_contacts:
                past = self.bracket_missing_end()
                if past is None:
                    self.need_align = self._heading_check = self.side_witness_needed = True
                    return True
                self._end_confirmed = True
        # the wall END point: the sweep touched the end face `past` mm behind L2, ~gap beyond the line
        g = self.prev_gap if self.prev_gap is not None else self.a.gap
        if self.toe_contacts and self._end_point is not None:
            p = self._body_to_world(*self._end_point[:2])
            self.pending.append((round(p[0], 1), round(p[1], 1), 'S'))
        elif not self.toe_contacts:
            p = self._body_to_world(-past, SIDE_Y + g)
            self.pending.append((round(p[0], 1), round(p[1], 1), 'S'))
        go = max(0.0, x8.TOE_RADIUS + self.a.gap - past - self.a.clear_short)
        walked, fg = self.walk_watching(go)
        self.log(ev='clear', past=round(past, 1), go=round(go), walked=round(walked))
        walked_clear = walked
        if fg is not None and getattr(self, '_end_confirmed', False):
            # Dec 18 (sim + lap 10, E->F): the sweep touched the end face, so this IS a convex corner; the wall
            # ahead is a farther one (wall I lies ~55 cm beyond E's end). Turning it into a concave corner
            # wrecked E->F. Stop clearing (back off if the toe is on it) and take the convex turn; the enter
            # walk makes up the shorter clear.
            self.log(ev='front_after_end', walked=round(walked), gap=round(fg, 1))
            if self.paired_front and self._turn_retries and self._right_block is not None:
                # A preceding right-hand obstruction is still unresolved on this
                # wall. A sweep may hit a seam; it does not cancel the front brake.
                # Treat the right toe only as a location to probe from the side.
                self.log(ev='end_front_conflict', retries=self._turn_retries)
                self.pending = [p for p in self.pending if p[2] != 'S']
                return self.concave(fg)
            if fg < CLEAR_FRONT_MIN:
                self.walk(-(CLEAR_FRONT_MIN - fg))
            fg = None
        if fg is not None:
            # Dec 15 (sim): the side miss was not a wall end (the robot had drifted off a short wall after a
            # 7 deg corner error) and the next wall is ahead: it is a CONCAVE corner. Drop the false end point
            # and take that corner instead of stopping the run.
            self.log(ev='front_during_clear', walked=round(walked), gap=round(fg, 1))
            if self.pending and self.pending[-1][2] == 'S':
                self.pending.pop()
            print(f'  wall {fg:.0f} mm ahead while passing the "wall end": a concave corner after all')
            return self.concave(fg)
        if self.toe_contacts:
            # The confirmed sweep found the next wall. A hit straight ahead
            # while clearing is only an obstacle to the clearing motion.
            self.pending = [p for p in self.pending if p[2] == 'S']
        self.mark()
        self.bot.turn(90)
        self.wall_yaw = None
        self.new_heading()
        # Enter: the new wall starts ~285 mm ahead (if the clear walk went as planned). X9 sim: slip
        # during the clear walk left the robot up to ~100 mm short or long of that, and the fixed
        # 380 mm walk + sideways seek then missed the wall or found the wrong one. So walk
        # ENTER_BLIND watching ahead, then side-probe every step until L2 touches the new wall.
        # X9 run 2026-11-29: the clear walk went 75 mm too far, so the new wall was out of L's
        # reach; L kept missing and the robot kept walking forward until R1 hit the next wall.
        # A miss once L2 is (by dead reckoning) beside the new wall means "too far", not "not
        # started yet": stop walking and strafe toward it (the seek below). The new wall starts
        # as far ahead as the body centre was from the old wall line.
        n_pend = len(self.pending)
        start = self.side_toe_y + g + max(0.0, go - walked_clear)   # dead reckoning: where the new wall begins
        walked, fg = self.walk_watching(ENTER_BLIND)
        touched, gap_l, strafed = False, None, 0.0
        while fg is None and walked < self.a.enter_max:
            r = self.bot.probe('L')
            if r['contact']:
                touched, gap_l = True, r['gap']
                break
            if walked >= start + ENTER_PAST and not self.a.enter_strafe:
                # Dec 15: L2 is beside the new wall by dead reckoning and L still misses -> the wall is out
                # of reach to the left. Walking on (to enter_max) left the robot near the wall's far end.
                # Find it now with the front probe (seek_by_turn), then settle as usual.
                if self.toe_contacts:
                    gap_l, wall = self.find_face_beyond_end(yaw_old)
                    if wall is not None:
                        return self.settle('convex', yaw_old, wall)
                    if gap_l is not None:
                        # A finite wall may only just have come alongside L.
                        # Measure its line before a strafe can move L past its end.
                        self.log(ev='enter_side_settle', gap=round(gap_l, 1))
                        return self.settle('convex', yaw_old)
                    candidate = self.scan_convex_line(yaw_old, 0.0)
                    if candidate is not None:
                        del self.pending[n_pend:]
                        return self.settle('convex', yaw_old, candidate)
                if self.seek_by_turn():
                    touched = True
                break
            if self.a.enter_strafe and walked >= start + ENTER_PAST and strafed < ENTER_STRAFE:
                strafed += self.strafe(self.a.seek)     # beside it by dead reckoning: strafe in
                continue
            w2, fg = self.walk_watching(self.a.step)
            walked += w2
        if strafed:
            self.log(ev='enter_seek', strafed=round(strafed), touched=int(touched))
        if touched and gap_l is not None and gap_l > self.a.gap + FAR_GAP:
            # L2 touched, but far out: strafe in first, so the settle probes are at the normal gap
            self.log(ev='enter_far', gap=round(gap_l, 1))
            self.strafe(min(gap_l - self.a.gap, self.a.seek_max))
        # No walk on until P is beside the wall too (Sean 2026-11-29: walls can be short, keep the
        # length for the next corner): A, 60 mm ahead of L2, is already beside it, so settle
        # measures the angle with L + A, and refine_angle() redoes it with A/P after one step.
        if self.toe_contacts and fg is not None and not touched and len(self.pending) > n_pend:
            line = self.confirm_enter_front_line(yaw_old, self.pending[-1])
            if line is not None:
                return self.settle('convex', yaw_old, line)
        ahead = self.pending[n_pend:]            # a wall ahead now is the wall AFTER the new one
        del self.pending[n_pend:]
        self.log(ev='enter', walked=round(walked), touched=int(touched), start=round(start),
                 front=round(fg, 1) if fg is not None else None)
        if fg is not None:
            # X9 wall D (38 cm): the next wall is already ahead. Settle on this short wall first;
            # the main loop's front probe then makes the concave turn.
            print(f'  wall {fg:.0f} mm ahead while entering: short wall, settling on it first')
        moved = 0.0
        while moved < self.a.seek_max:
            r = self.bot.probe('L')
            if r['contact']:
                break
            moved += self.strafe(self.a.seek)
        else:
            if not self.seek_by_turn():
                print('  no wall found after the convex turn: stopping')
                return False
        self.log(ev='seek', moved=round(moved))
        ok = self.settle('convex', yaw_old)
        self.pending += ahead
        return ok

    def seek_by_turn(self):
        """Dec 15 lap (ripple, raw odometry): after the D->E convex turn the new wall stayed out of L's reach for
        the whole enter walk, and sideways seeking (250 mm) never reached it either: the run stopped. Fallback that
        uses only the front probe and walking (reliable in any gait): face the wall (turn left 90), walk up to it
        watching ahead, stop with L1 SEEK_FACE_GAP from it, turn back. L2 is then ~a.gap from the wall."""
        self.log(ev='seek_turn_start')
        n_pend = len(self.pending)
        entry_yaw = self.bot.yaw()
        self.bot.turn(90)
        walked, fg = 0.0, None
        limit = SEEK_FACE_MAX
        if self.toe_contacts:
            limit = min(limit, self.side_toe_y + self.a.gap + self.a.seek_max - x8.L1_X)
        self._face_search = self.toe_contacts
        try:
            while fg is None and limit - walked > 1:
                w, fg = self.walk_watching(min(self.a.step, limit - walked))
                walked += w
                if w < 1.0 and fg is None:
                    break
        finally:
            self._face_search = False
        if self.toe_contacts:
            # Here the front leg looks across the current wall, not ahead to
            # the following wall. The side probes establish the wall on return.
            del self.pending[n_pend:]
        if fg is None:
            if self.toe_contacts and walked > 1:
                self.walk(-walked)
            self.bot.turn(x9_close.wrap(entry_yaw - self.bot.yaw()))
            self.log(ev='seek_turn', walked=round(walked), front=None)
            return False
        face = self.side_toe_y + self.a.gap - x8.L1_X       # L1 gap that leaves L2 at a.gap after turning back
        if fg > face + 10 and self.paired_front:
            self.log(ev='seek_front_hold', gap=round(fg, 1))
        elif fg > face + 10 or (self.toe_contacts and fg < face - 10):
            if self.motion_table is not None:
                self.walk(fg - face)
            else:
                self.bot.walk(fg - face)
        self.bot.turn(x9_close.wrap(entry_yaw - self.bot.yaw()))
        self.log(ev='seek_turn', walked=round(walked), front=round(fg, 1))
        for _ in range(4):
            if self.bot.probe('L')['contact']:
                return True
            self.strafe(self.a.seek)
        return False

    def no_progress(self):
        """Dec 13 watchdog for every loop of run(): NO_PROGRESS_N passes in a row with < NO_PROGRESS_MM walked
        along the wall and no new corner = a loop that goes nowhere (whatever its cause): stop the run with a
        clear event instead of probing for ever. True = stop."""
        mark = (len(self.corners), getattr(self, 'closed', False))
        d = getattr(self, 'dist', 0.0)
        if (getattr(self, '_np_mark', None) != mark or d - self._np_d0 >= NO_PROGRESS_MM
                or (not self.short_probes and d < self._np_d0)):
            self._np_mark, self._np_d0, self._np_n = mark, d, 0
            return False
        self._np_n += 1
        if self._np_n >= NO_PROGRESS_N:
            self.log(ev='no_progress', passes=self._np_n, walked=round(d - self._np_d0, 1))
            print(f'  NO PROGRESS: {self._np_n} passes walked {d - self._np_d0:.0f} mm and found no corner: stopping '
                  'the run (restart it from here; utils.stitch joins the two logs)')
            return True
        return False

    def battery_low(self):
        """Dec 13: lap 2 run 2 ended with the frames simply stopping at 5.7 V (the ESP32 browned out mid-move).
        Check the standing bus voltage every pass: warn at BATT_WARN_V, stop cleanly (logs saved, stitchable)
        after 3 passes below BATT_STOP_V. True = stop."""
        try:
            v = float(self.bot.link.frame.get('v_bus', float('nan')))
        except Exception:
            return False
        if v != v or v <= 0:
            return False
        if v < BATT_WARN_V and not getattr(self, '_batt_warned', False):
            self._batt_warned = True
            self.log(ev='battery_warn', v=round(v, 2))
            print(f'  BATTERY {v:.2f} V: getting low')
        self._batt_n = getattr(self, '_batt_n', 0) + 1 if v < BATT_STOP_V else 0
        if self._batt_n >= 3:
            self.log(ev='battery_low', v=round(v, 2))
            print(f'  BATTERY {v:.2f} V: stopping the run before the robot browns out. Charge, put it back where it '
                  'stands now, start a new run, then join the logs with python3 -m utils.stitch')
            return True
        return False

    def run(self):
        self.new_wall_record()
        while not self.closed and (not self.a.corners or len(self.corners) < self.a.corners):
            if self.a.max_steps and self.k >= self.a.max_steps:
                break
            self.k += 1
            if self.no_progress() or self.battery_low():
                return
            if self.need_align:
                if self.align() is None:
                    if self.k == 1:
                        print('  A/P found no wall at the start: place L2 ~25 mm from the wall')
                        return
                    extra = self.ap_lost()
                    if extra is not None:
                        if not self.convex(extra):
                            return
                        continue
                elif self.closed:
                    break
                elif self.k == 1:
                    if self.a.height:
                        self.measure_height()
            self.observe_wall_drift()
            f = self.front()
            if f['contact']:
                self._new_bend = None
            if f['contact'] and f.get('left'):
                if not self._ignore_left and self.k >= self._shallow_retry_at:
                    self.log(ev='front_left', ext=f['ext'], bx=round(f['bx']), by=round(f['by']))
                    if not self.shallow(f):
                        return
                    continue
                if self.toe_contacts:
                    self.pending.clear()
            if f['contact'] and not f.get('left'):
                if f.get('guard_only'):
                    f = self.review_front_guard(f)
                    if f is None:
                        continue
                self._front_guard = None
                g = self.front_distance(f)
                self.log(ev='front', side=f.get('side'), ext=f['ext'], gap=round(g, 1),
                         guard_only=bool(f.get('guard_only')))
                hint = f.get('left_hint')
                if not f.get('guard_only') and self.toe_contacts and f.get('probe_frame') is not None:
                    hint = self.pending[-1]
                if not self.concave(g, front_hint=hint):
                    return
                continue
            bend = getattr(self, '_new_bend', None)
            self._new_bend = None
            if bend and bend[0] == self._wid:
                if not self.confirm_side_transition(bend[1], bend[2]):
                    self._turn_in_steps(x9_close.wrap(bend[1] - self.bot.yaw()))
                    self.front_check_needed = True
                continue
            res = self.direct_step() if self.a.ctrl == 'direct' else self.ekf_step()
            if res == 'shallow':
                if not self.shallow_side():
                    return
                continue
            if res:
                if not self.convex():
                    return
        if self.closed:
            self.log(ev='lap_stop', reason='loop_closed')
        else:
            reason = 'max_steps' if self.a.max_steps and self.k >= self.a.max_steps else 'max_corners'
            self.log(ev='lap_stop', reason=reason, corners=len(self.corners))
            print(f'  stopped without closing the loop ({len(self.corners)} corners)')

    def map_json(self):
        walls = [dict(n=w['n'], yaw=round(w['yaw'], 2) if w['yaw'] is not None else None, pts=w['pts'],
                      height=w['height'], length_odo=w.get('length_odo'), pose_start=w['pose_start'])
                 for w in self.walls]
        return dict(closed=self.closed, kind=self.kind, corners=self.corners, walls=walls)


def report(m):
    walls = [w for w in m['walls'] if w['yaw'] is not None and w['pts']]
    if not m['closed'] or len(walls) < 4:
        return
    L, t, th1, c0 = x9_close.lap_polygon(walls)
    # Dec 15 (Sean): back on wall 1 the true turn is +-360: the gyro's excess over the lap time is its drift;
    # every wall direction is corrected by drift * time (lengths stay the walked ones)
    wg, rate = x9_close.drift_correct(walls, m.get('corners'))
    if rate is not None:
        _, t, th1, _ = x9_close.lap_polygon(wg)
        print(f'gyro drift from the 360 deg closure: {rate:+.2f} deg/min, wall directions corrected')
    res = x9_close.close_loop(L, t, th1)
    r0 = res['r0']
    print(f'\nmap ({len(L)} walls, {m["kind"]}): closure residual {r0[0]:+.1f} deg, '
          f'{math.hypot(r0[1], r0[2]) / 10:.1f} cm before correction')
    print(f"{'wall':>5} {'raw cm':>7} {'corr cm':>8} {'turn':>7} {'corr':>7}  height")
    for i in range(len(L)):
        h = walls[i + 1]['height']
        hs = '' if h is None else (f"{h['lo']}-{h['hi']} mm" if h['hi'] is not None else f">{h['lo']} mm")
        print(f'{i + 1:>5} {L[i] / 10:7.1f} {res["L"][i] / 10:8.1f} {t[i]:+7.1f} {res["a"][i]:+7.1f}  {hs}')


def _solve(A, b):
    """Gaussian elimination with partial pivoting (small dense systems, no numpy on the robot PC path)."""
    n = len(b)
    M = [row[:] + [b[i]] for i, row in enumerate(A)]
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(M[r][c]))
        if abs(M[p][c]) < 1e-12:
            raise ZeroDivisionError
        M[c], M[p] = M[p], M[c]
        for r in range(c + 1, n):
            f = M[r][c] / M[c][c]
            for k in range(c, n + 1):
                M[r][k] -= f * M[c][k]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        x[r] = (M[r][n] - sum(M[r][k] * x[k] for k in range(r + 1, n))) / M[r][r]
    return x



def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--step', type=float, default=x8.FRONT_SAFE)
    ap.add_argument('--side-every', type=int, default=2)
    ap.add_argument('--gap', type=float, default=25)
    ap.add_argument('--trend', type=float, default=0.15)
    ap.add_argument('--gap-tol', type=float, default=10)
    ap.add_argument('--turn-room', type=float, default=x8.TOE_RADIUS + 30)
    ap.add_argument('--enter-max', type=float, default=600, help='mm: give up side-probing for the new wall after a convex turn')
    ap.add_argument('--enter-strafe', action='store_true',
                    help='after a convex turn, strafe toward the new wall once dead reckoning says L2 is past its start '
                         'and L still misses (off: X9 sim, strafing early drove L1 into the H/I corner)')
    ap.add_argument('--clear-short', type=float, default=CLEAR_SHORT, help='mm: aim the convex clear walk this much short')
    ap.add_argument('--seek', type=float, default=40)
    ap.add_argument('--seek-max', type=float, default=250)
    ap.add_argument('--corners', type=int, default=14, help='safety stop after this many corners')
    ap.add_argument('--max-steps', type=int, default=400)
    ap.add_argument('--gate', type=float, default=x8.EKF_GATE)
    ap.add_argument('--odo', choices=['slope', 'fixed'], default='fixed')
    ap.add_argument('--no-height', dest='height', action='store_false', help='skip the wall-height probes')
    ap.add_argument('--gait', choices=['tripod', 'ripple', 'wave'], default='ripple',
                    help='walking gait (default ripple: no per-call start/stop surge)')
    ap.add_argument('--front-probe', choices=['G', 'F'], default='G',
                    help='G = L-path front probe for shallow corners (Dec 13 firmware); F = straight (older firmware)')
    add_link_args(ap)
    a = ap.parse_args()
    a.ctrl = 'ekf'

    bot = Robot(open_link(a), gait=a.gait)
    bot.odo_mode = a.odo
    print(f'frames -> {bot.log_path}')
    os.makedirs('logs', exist_ok=True)
    stamp = time.strftime('%Y%m%d_%H%M%S')
    fol = LoopFollower(bot, a)
    try:
        bot.ready()
        input('robot next to the start wall on its LEFT, L2 toe ~25 mm away. Enter to start: ')
        fol.run()
    except (TimeoutError, RuntimeError) as e:
        print(f'\n{e}')
    except KeyboardInterrupt:
        print()
    finally:
        m = fol.map_json()
        with open(os.path.join('logs', f'x9map_{stamp}.json'), 'w') as fh:
            json.dump(m, fh, indent=1)
        print(f'map -> logs/x9map_{stamp}.json')
        for name, rows in ((f'x9_{stamp}.csv', fol.corners), (f'x9steps_{stamp}.csv', fol.steps)):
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
            report(m)
        except Exception as e:                  # the map is saved either way
            print(f'map report failed: {e}')
        try:
            bot.close()
        except SystemExit:
            pass


if __name__ == '__main__':
    main()

