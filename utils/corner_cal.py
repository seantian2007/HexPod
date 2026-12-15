"""Corner scale calibration (Dec 12 experiment): measure a wall's walk scale s with a probe leg
used as a ruler against the wall ahead (front leg L1, side F) or behind (rear leg L3, side R).

Idea (lecture 2, section 1): the probe reads the distance to a wall to ~3-5 mm, independent of
how the feet slip. Step away from the wall, probe, step back toward it, probe: the change of the
probed gap is the REAL step, the odometry gives the COMMANDED step, so
        s = real / commanded = -sgn * (gap_after - gap_before) / u_x
with u_x = commanded body-x motion (from the robot's odometry, mm) and sgn = +1 when the wall is
ahead (F), -1 when it is behind (R). Every move between two probes gives one estimate of s; the n
round trips give ~2n estimates; forward moves (u_x > 0, the direction the robot walks along the
wall) and backward moves are kept apart (they differ, X3: backward ~0.9 of forward).

Used at a concave (right) corner, Sean's rule:
  * before the right turn: front leg on the wall ahead -> s of the wall being finished (s_end)
  * after the turn: rear leg on the wall just left (now behind) -> s of the new wall (s_start)
  * the new wall's s = both merged if it also ends in a right turn, else its s_start only.

    cal = CornerCal(bot, walk, n=4)          # walk(dist) = the follower's heading-holding walk
    res = cal.run('F')                       # dict(s_fwd, sd_fwd, n_fwd, s_back, ..., stops, last_gap)
"""
import math
import statistics

from utils.calib import probe_gain

CAL_N = 2            # round trips (away + back) per REAR calibration (the front uses MATCH_N matched steps).
                     # 4 -> 2 on Dec 13: calibration was 30 % of lap 3
CAL_STEP = 50.0      # mm (real, slope-scale estimate) per move away from the wall. 40 -> 50 (exp2 run 151816:
                     # s depends on the length of one walk call; 28-40 mm walks gave 0.6-0.95, the 50 mm walks of
                     # exp1 1.14-1.25) = the wall follower's --step, so s is measured for the walks it corrects.
                     # Reach: front probe sees gap <= ~68 mm; a far stop out of reach comes back (step x 0.8)
CAL_NEAR = 12.0      # mm: gap at the near stop (toe to wall)
CAL_LIFT = 30.0      # mm: probe lift (as x8_follow's front probe)
APPROACH_MAX = 40.0  # mm: never move further than this toward the wall without probing
APPROACH_TRIES = 4    # approach moves at most, then skip this calibration (Dec 12: stuck 90 tries)
APPROACH_MIN_GAIN = 5.0   # mm: an approach move that shrinks the gap less than this = stuck -> skip
APPROACH_STALL_N = 1      # that many such moves in a row before skipping
APPROACH_TOL = 8.0   # mm: near enough
REAR_SEARCH = 120.0  # mm: rear wall not felt at first -> back up at most this far (in APPROACH_MAX pieces)
MIN_U = 15.0         # mm: moves shorter than this give no estimate (too noisy)
FALSE_DROP = 20.0    # mm: after a move AWAY from the wall the gap cannot shrink by more than this (Dec 14 lap 5:
                     # a back-off of 15 mm read 59 -> 4.4 mm, a current-threshold trigger) -> false contact, re-probe
END_IN_STEP, END_IN_TRIES = 30.0, 5   # a front calibration that ends out of reach walks in until the probe touches
REAR_THRESH = 110.0  # mA: rear probe contact threshold (150 elsewhere). exp2 run 151816: the rear contact is
                     # caught 2-3 mm after the current starts rising (not late), but it jolts the body ~2x
                     # harder than the front one, and the ruler read 10-45 mm more than the probe = the
                     # body slid forward. Free-air noise there: 2 frames in a row reach at most +76 mA.
REAR_FAST = 25.0     # mm/s out to SLOW_MARGIN short of where the wall should be, then the firmware's slow
SLOW_MARGIN = 25.0   # speed (10 mm/s for R since the Dec 12 firmware fix, 20 before)
NEAR_TOL = 10.0      # mm: after a return the gap must be <= near + this, else extra approach moves (no estimate)
NEAR_FIX_MAX = 3     # at most this many extra approach moves per round trip
OUTLIER = 0.30       # an estimate further than this from the median is dropped
# Dec 13 (lap 1+2 calibrations): forward calibration moves fit real = 1.32 u - 12 mm (47 moves, all short and all
# right after a backward move), so s_fwd ~0.95 while the walls need ~1.25-1.45. To split a loss on the first move
# after a reversal from the scale itself, the front calibration ends with PAIR_N pairs of two EQUAL forward moves:
# from ~PAIR_FAR mm, PAIR_STEP forward (after the backward move = 'rev'), PAIR_STEP again ('cont'). Logged apart.
PAIR_N = 0           # 25 mm pairs (lap 3): off by default since the matched steps below
# Dec 13 lap 3: the walk scale depends on the walk CALL (25 mm moves s ~0.8, normal --step walks ~1.25), so a
# calibration move must be the same call as along the wall. Front: back off (closed loop on the probe) to
# MATCH_FAR, then ONE --step walk toward the wall, probe = one s. MATCH_N times; no approach / round trips.
MATCH_N = 3
MATCH_FAR = 68.0          # mm gap to aim for before a matched step (front probe sees <= ~77)
MATCH_FAR_OK = (60.0, 78.0)
MATCH_BACK_RATIO = 1.7    # first guess, commanded / achieved backward mm (backward s ~0.6)
MATCH_BACK_MAX = 120.0
MATCH_BACK_TRIES = 3
PAIR_FAR = 70.0      # mm gap to start a pair from (front probe sees <= ~77)
PAIR_STEP = 25.0     # mm (real, estimate) per pair move: 70 -> 45 -> 20


def body_u(o0, o1):
    """Commanded motion between two odometry readings (odo_x, odo_y, odo_yaw), in the body frame
    of the first one: (u_x forward, u_y left), mm."""
    dx, dy = o1[0] - o0[0], o1[1] - o0[1]
    c, s = math.cos(math.radians(o0[2])), math.sin(math.radians(o0[2]))
    return c * dx + s * dy, -s * dx + c * dy


def summarize(vals):
    """Robust mean of scale estimates: drop those > OUTLIER from the median. dict(s, sd, sem, n, dropped)."""
    if not vals:
        return dict(s=None, sd=None, sem=None, n=0, dropped=0)
    med = statistics.median(vals)
    keep = [v for v in vals if abs(v - med) <= OUTLIER]
    if not keep:  # e.g. two estimates more than 2*OUTLIER apart: the median sits between them
        keep = list(vals)
    s = statistics.mean(keep)
    sd = statistics.stdev(keep) if len(keep) > 1 else None
    return dict(s=s, sd=sd, sem=sd / math.sqrt(len(keep)) if sd is not None else None,
                n=len(keep), dropped=len(vals) - len(keep))


def merge(a, b, floor=0.02):
    """Inverse-variance merge of two calibration results (dicts with s, sem). Either may be None."""
    ok = [x for x in (a, b) if x and x.get('s') is not None]
    if not ok:
        return None
    if len(ok) == 1:
        return dict(s=ok[0]['s'], sem=max(ok[0]['sem'] or floor, floor), parts=1)
    w = [1.0 / max(x['sem'] or floor, floor) ** 2 for x in ok]
    s = sum(wi * x['s'] for wi, x in zip(w, ok)) / sum(w)
    return dict(s=s, sem=1.0 / math.sqrt(sum(w)), parts=2)


class CornerCal:
    def __init__(self, bot, walk, run=None, n=CAL_N, step=CAL_STEP, near=CAL_NEAR, ruler=None, between=None,
                 along=None, lat=None):
        """walk(dist): heading-holding walk, + forward, returns the real mm (estimate).
        run: RunLog (or None). ruler(label) -> mm or None: ask a person for the true gap (exp2).
        between(): called after every round trip (exp4: side probe, strafe back to the wall on the
        left if the back-and-forth walking slipped away from it); True = it moved the robot.
        along(): the caller's dead-reckoned forward displacement (mm, signed) so far; each stop records it,
        and the result's 'book' compares the block's net odometry with the probe-measured net move.
        lat(): the caller's dead-reckoned sideways displacement (mm, + = left), for oblique end walls."""
        self.bot, self.walk, self.log = bot, walk, run
        self.between = between
        self.n, self.step, self.near = n, step, near
        self.pairs = PAIR_N
        self.match = MATCH_N
        self.match_step = step       # the caller sets its --step (the wall walk); CAL_STEP until then
        self.ruler = ruler
        self.along, self.lat = along, lat
        self.gains = probe_gain()

    def _ev(self, kind, **kw):
        if self.log is not None:
            self.log.ev(kind, **kw)

    def gap(self, side, ext, letter=None):
        letter = letter or getattr(self, 'letter', side)
        g = self.gains['front' if side == 'F' else ('rear_r3' if letter == 'B' else 'rear')]
        return (ext - g['b']) / g['a']

    def move(self, d):
        """walk(d) and update the gap we expect at the next stop (for the rear probe's fast phase)."""
        self.last_toward = (1.0 if self.side == 'F' else -1.0) * d
        real = self.walk(d)
        if real is None:
            self.expect = None
        elif self.expect is not None:
            sg = 1.0 if self.side == 'F' else -1.0
            self.expect -= sg * math.copysign(abs(real), d)
        return real

    def stop(self, side, label, _retry=True):
        """Probe the end wall standing still; record gap + odometry."""
        if side == 'R':
            # softer, slower contact (see REAR_THRESH): fast only where the wall cannot be yet
            g = self.gains['rear']
            slow = 0.0 if self.expect is None else max(0.0, g['a'] * self.expect + g['b'] - SLOW_MARGIN)
            r = self.bot.probe(getattr(self, 'letter', side), thresh_ma=REAR_THRESH, max_mm=95, lift_mm=CAL_LIFT,
                               v_fast=REAR_FAST, slow_from=slow)
        else:
            r = self.bot.probe(side, max_mm=95, lift_mm=CAL_LIFT)  # slow all the way: most accurate
        f = self.bot._frame()
        rec = dict(label=label, contact=int(r['contact']), ext=round(r['ext'], 1),
                   gap=round(self.gap(side, r['ext']), 1) if r['contact'] else None,
                   odo=(f['odo_x'], f['odo_y'], f['odo_yaw']), imu_yaw=round(f['imu_yaw'], 2),
                   frame=int(f['frame']) if 'frame' in f else None, probe=getattr(self, 'letter', side),
                   along=round(self.along(), 1) if self.along is not None else None,
                   lat=round(self.lat(), 1) if self.lat is not None else None)
        prev = next((x for x in reversed(self.stops) if x['contact']), None) if self.stops else None
        away = getattr(self, 'last_toward', 0.0) < -5.0
        if (rec['contact'] and prev is not None and self.stops[-1] is prev and away
                and rec['gap'] < prev['gap'] - FALSE_DROP):
            # moved away from the wall but the wall came closer: not physical -> false contact
            self._ev('cal_false_contact', side=side, label=label, gap=rec['gap'], prev_gap=prev['gap'],
                     moved=round(self.last_toward, 1), ext=rec['ext'], retry=int(_retry))
            print(f'    cal {side} {label:9s} gap {rec["gap"]:.1f} after moving away from {prev["gap"]:.1f}: false contact')
            if _retry:
                self.last_toward = -10.0                # still "after moving away" for the re-probe
                return self.stop(side, label + '_re', _retry=False)
            rec['contact'], rec['gap'], rec['false'] = 0, None, 1
        self.expect = rec['gap'] if rec['contact'] else None
        if self.ruler is not None:
            rec['ruler'] = self.ruler(f'{side} {label}')
        self.stops.append(rec)
        self._ev('cal_stop', side=side, **{k: v for k, v in rec.items() if k != 'odo'}, odo=list(rec['odo']))
        g = f"gap {rec['gap']:.1f} mm" if rec['contact'] else 'no contact'
        print(f'    cal {side} {label:9s} ext {rec["ext"]:5.1f}  {g}')
        return rec

    def run_side(self, side):
        sg = 1.0 if side == 'F' else -1.0           # moving by +sg*d goes TOWARD the wall
        self.stops = []
        self.side, self.expect = side, None
        if self.log is not None:
            self.log.ctx['cal'] = side
        try:
            r = self.stop(side, 'start')
            moved = 0.0
            while not r['contact'] and side == 'R' and moved < REAR_SEARCH:
                d = min(APPROACH_MAX, REAR_SEARCH - moved)
                self.move(-d)                     # back up toward the wall behind, probing every piece
                moved += d
                r = self.stop(side, 'search')
            if not r['contact']:
                print(f'    cal {side}: no wall within reach, no calibration here')
                return self.result(side, ok=False, why='no_wall')
            if side == 'F' and self.match > 0:
                self.match_block(side, sg, r)
                self.end_in(side, sg)
                return self.result(side, ok=True)
            tries = stalls = 0
            while r['gap'] > self.near + APPROACH_TOL:
                if tries >= APPROACH_TRIES:
                    return self.skip(side, 'approach_tries', tries, r['gap'])
                g0 = r['gap']
                self.move(sg * min(APPROACH_MAX, r['gap'] - self.near))
                r = self.stop(side, 'approach')
                tries += 1
                if not r['contact']:
                    return self.result(side, ok=False, why='lost_on_approach')
                stalls = stalls + 1 if g0 - r['gap'] < APPROACH_MIN_GAIN else 0
                if r['gap'] > self.near + APPROACH_TOL and stalls >= APPROACH_STALL_N:
                    # Dec 12 run 200126: after G->H the rear gap stalled at 41-45 mm for 90 tries (the body
                    # did not get closer: a leg against the wall / the backward steps slipping)
                    return self.skip(side, 'approach_stuck', tries, r['gap'], g0 - r['gap'])
            for i in range(self.n):
                self.move(-sg * self.step)        # away from the wall
                far = self.stop(side, f'far{i + 1}')
                if not far['contact']:            # out of reach (scale larger than assumed): come back
                    self.move(sg * self.step * 0.8)
                    self.step *= 0.8
                else:
                    self.move(sg * max(MIN_U, far['gap'] - self.near))   # back to the near spot
                r = self.stop(side, f'near{i + 1}')
                # exp2 run 151816 (rear): the return fell short every time (rear probe under-reads the gap,
                # the body slid while probing), the gap crept 35 -> 110 mm. Close the loop: walk in again
                # until the gap is back near `near` (also after a miss above). These moves give no estimate
                # (short, a different length than the calibration moves): the stop after one is 'resume'.
                fixes = 0
                while r['contact'] and r['gap'] > self.near + NEAR_TOL and fixes < NEAR_FIX_MAX:
                    self.move(sg * min(APPROACH_MAX, max(MIN_U, r['gap'] - self.near)))
                    fixes += 1
                    r = self.stop(side, f'fix{i + 1}.{fixes}')
                    r['resume'] = 1
                if not r['contact']:
                    break
                if self.between is not None and i < self.n - 1 and self.between():
                    r = self.stop(side, f'resume{i + 1}')   # a strafe is not a calibration move:
                    r['resume'] = 1                          # no estimate from near -> resume
                    if not r['contact']:
                        break
            if side == 'F' and r['contact'] and self.pairs > 0:
                self.pair_block(side, sg)
            return self.result(side, ok=True)
        finally:
            if self.log is not None:
                self.log.ctx.pop('cal', None)

    def match_block(self, side, sg, r):
        """MATCH_N x: back off (probe after each move) to a gap in MATCH_FAR_OK, then one match_step walk
        toward the wall (the wall-following call) and probe: that move is one s ('step')."""
        ratio = getattr(self, 'back_ratio', MATCH_BACK_RATIO)   # learned, kept across corners
        for k in range(self.match):
            for t in range(MATCH_BACK_TRIES):
                if MATCH_FAR_OK[0] <= r['gap'] <= MATCH_FAR_OK[1]:
                    break
                want = MATCH_FAR - r['gap']
                g0 = r['gap']
                if want > 0:
                    req = min(MATCH_BACK_MAX, want * ratio * 0.9)   # 0.9: rather short than out of reach
                    self.move(-sg * req)
                else:
                    req = -min(30.0, -want)
                    self.move(sg * min(30.0, -want))
                r = self.stop(side, f'm{k + 1}_back')
                if not r['contact']:                 # backed out of reach: come in again (no estimate)
                    self.move(sg * 30.0)
                    r = self.stop(side, f'm{k + 1}_in')
                    r['resume'] = 1
                    if not r['contact']:
                        return
                    ratio = min(3.0, ratio * 0.8)
                elif req > 0 and r['gap'] - g0 > 5:
                    ratio = min(3.0, max(0.8, req / (r['gap'] - g0)))
                self.back_ratio = ratio
            if not MATCH_FAR_OK[0] <= r['gap'] <= MATCH_FAR_OK[1]:
                self._ev('cal_match_lost', side=side, round=k + 1, gap=r['gap'])
                print(f'    cal {side}: could not back off to {MATCH_FAR:.0f} mm (gap {r["gap"]:.1f}), stop here')
                return
            self.move(sg * self.match_step)
            r = self.stop(side, f'm{k + 1}_step')
            if not r['contact']:
                return

    def end_in(self, side, sg):
        """A front calibration that ended out of reach: walk in until the probe touches again, so that the
        turn starts from a measured gap (Dec 14 lap 5 turned from a stale gap ~80 mm too far back)."""
        for t in range(END_IN_TRIES):
            if self.stops and self.stops[-1]['contact']:
                return
            self.move(sg * END_IN_STEP)
            r = self.stop(side, f'end_in{t + 1}')
            r['resume'] = 1
        self._ev('cal_end_lost', side=side)

    def pair_block(self, side, sg):
        """PAIR_N x: back off to ~PAIR_FAR, then two equal forward moves (rev, cont), probing after each."""
        r = self.stops[-1]
        for k in range(self.pairs):
            self.move(-sg * max(MIN_U, PAIR_FAR - r['gap']))
            r = self.stop(side, f'pair{k + 1}_far')
            if not r['contact']:                   # out of reach: come back, no pair
                self.move(sg * 30.0)
                self.stop(side, f'pair{k + 1}_lost')
                return
            for kind in ('rev', 'cont'):
                self.move(sg * PAIR_STEP)
                r = self.stop(side, f'pair{k + 1}_{kind}')
                if not r['contact']:
                    return

    def result(self, side, ok, why=None):
        sg = 1.0 if side == 'F' else -1.0
        fwd, back, pairs = [], [], []
        pair_s = {'rev': [], 'cont': [], 'step': []}
        for a, b in zip(self.stops, self.stops[1:]):
            if not (a['contact'] and b['contact']) or b.get('resume'):
                continue
            ux, uy = body_u(a['odo'], b['odo'])
            if abs(ux) < MIN_U:
                continue
            s = -sg * (b['gap'] - a['gap']) / ux
            kind = b['label'].split('_')[-1] if (b['label'].startswith('pair') or b['label'][:1] == 'm') else None
            pairs.append(dict(ux=round(ux, 1), uy=round(uy, 1), dgap=round(b['gap'] - a['gap'], 1), s=round(s, 4),
                              **({'kind': kind} if kind else {})))
            if kind in pair_s and ux > 0:
                pair_s[kind].append(dict(s=round(s, 4), ux=round(ux, 1), real=round(-sg * (b['gap'] - a['gap']), 1)))
                continue                           # kept apart: s_fwd keeps its old meaning
            (fwd if ux > 0 else back).append(s)
        F, B = summarize(fwd), summarize(back)
        last = self.stops[-1]['gap'] if self.stops and self.stops[-1]['contact'] else None
        book = self.book(side)
        res = dict(side=side, ok=ok and (F['n'] > 0 or bool(pair_s['step'])), why=why, book=book, s_fwd=F['s'], sd_fwd=F['sd'], sem=F['sem'],
                   n_fwd=F['n'], dropped_fwd=F['dropped'], s_back=B['s'], sd_back=B['sd'], n_back=B['n'],
                   pairs=pairs, pair_rev=pair_s['rev'], pair_cont=pair_s['cont'], match=pair_s['step'], last_gap=last, n_stops=len(self.stops), gains=self.gains[
                       'front' if side == 'F' else 'rear'])
        if res['ok']:
            sd = f", sd {F['sd']:.3f} -> +-{F['sem']:.3f}" if F['sd'] is not None else ''
            fw = f"forward s = {F['s']:.3f} ({F['n']} moves{sd})" if F['s'] is not None else 'no round trips'
            print(f"    ==> {side} calibration: {fw}"
                  + (f", backward s = {B['s']:.3f} ({B['n']})" if B['s'] is not None else ''))
            for kind in ('rev', 'cont', 'step'):
                if pair_s[kind]:
                    print(f"        pair {kind:4s}: s " + ' '.join(f"{p['s']:.3f}" for p in pair_s[kind]))
        self._ev('cal_result', **{k: v for k, v in res.items()})
        return res

    def skip(self, side, why, tries, gap, gain=None):
        """Give up on this calibration (the lap carries on without it)."""
        g = f', last step {gain:+.1f} mm' if gain is not None else ''
        print(f'    cal {side} skipped: {why} after {tries} approach tries, gap {gap:.1f} mm{g}')
        self._ev('cal_skipped', side=side, why=why, tries=tries, gap=round(gap, 1),
                 gain=round(gain, 1) if gain is not None else None)
        return self.result(side, ok=False, why=why)

    def stop_probe(self, letter):
        """One rear probe standing still with leg L3 ('R') or R3 ('B'): the gap (mm) or None. Uses the
        rear probe line for both legs (R3 is the mirror of L3; check with exp2 --rear-probe B)."""
        r = self.bot.probe(letter, thresh_ma=REAR_THRESH, max_mm=95, lift_mm=CAL_LIFT, v_fast=REAR_FAST, slow_from=0)
        self._ev('rear_ap_probe', probe=letter, contact=int(r['contact']), ext=round(r['ext'], 1))
        return self.gap('R', r['ext'], letter) if r['contact'] else None

    def book(self, side):
        """Net forward move of this block from the first to the last stop that touched the end wall:
        measured by the probe (the gap change) and by the caller's odometry (along()). Lap 1 (Dec 12):
        odometry over-counted the backward steps by ~40 %, so a calibration block moved the dead-reckoned
        pose 50-300 mm the wrong way. The caller replaces odometry with the probe value (corr_mm)."""
        hit = [x for x in self.stops if x['contact'] and x.get('along') is not None]
        if len(hit) < 2:
            return None
        a, b = hit[0], hit[-1]
        probe = (a['gap'] - b['gap']) if side == 'F' else (b['gap'] - a['gap'])   # + = forward
        odo = b['along'] - a['along']
        lat = (b['lat'] - a['lat']) if a.get('lat') is not None and b.get('lat') is not None else 0.0
        # probe_mm assumes an end wall square to the heading. On an oblique one (corner turn c) a sideways
        # move l changes the gap too: front gap by -l*cot|c|, rear gap by -l*cot|c| (the caller corrects).
        return dict(probe_mm=round(probe, 1), odo_mm=round(odo, 1), corr_mm=round(probe - odo, 1),
                    lat_mm=round(lat, 1), n=len(hit))

    def run(self, side, probe=None):
        """Calibrate on the wall ahead (side 'F') or behind (side 'R'). Returns the result dict.
        probe: the firmware probe letter for the rear wall, 'R' (L3, default) or 'B' (R3, Dec 13 firmware)."""
        self.letter = probe or side
        return self.run_side(side)
