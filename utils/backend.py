"""Offline back end (Dec 12): factor-graph smoothing of one lap from the raw log of exp3 / exp4.

    python3 -m utils.backend logs/exp4_formal_<stamp>/                    # default model for the recorded run
    python3 -m utils.backend logs/exp4_formal_<stamp>/ --only full no_cal
    python3 -m utils.backend logs/exp4_formal_<stamp>/ --truth ""          # no tape comparison

Reads only the run folder (frames csv, events.jsonl, config.json, frontend_map.json), so the same
log can be solved again with any set of factors (the ablations).

Variables
  x_k = (p_k, psi_k)   robot pose at every probe stop (body centre, mm; heading, rad)
  l_w = (alpha_w, d_w) wall line w: points q with n(alpha_w) . q = d_w   (n = normal, pointing from
                       the wall's left-hand side... simply: the unit vector alpha_w)
  s_w                  walk scale on wall w (real / commanded, forward)
Factors (residual / sigma)
  odometry  R(psi_a)^T (p_b - p_a) - [ sum_w s_w u_w + strafe + turn shift ]   commanded motion u from the
            50 Hz odometry between the two stops, rotated with the gyro; walking lateral = 0 (the
            front end steers against the slip), strafes use STRAFE_SCALE_L / _R
  gyro      psi_b - psi_a - (imu_yaw_b - imu_yaw_a)
  contact   n_w . (p_k + R(psi_k) f) - d_w      f = touching toe's wall point in the body frame from the
            probe line (side L / A / P: (x, SIDE_Y + gap); front F: (L1_X + gap, L1_Y))
  slope     s_w - (A + B theta_w)              theta_w = mean floor slope of the walks on wall w (ablation with_slope only)
  corner    s_w - s_hat                       every corner calibration of wall w (exp4)
  anchor    x_0 = (0, 0, imu_yaw_0)
  weak      s_w - 1  (sigma 0.5), so a wall with no scale information still has a solution
Loop closure = data association: after the closing corner (event loop_closed, m corners) wall m-1 is
wall 0 again and wall m is wall 1 (same line variables, same s).

Ablations (each is a full solve):
  full         everything except the slope prior
  no_cal       without the corner-calibration factors
  with_slope   the old default: plus the slope prior (not used by default since Dec 18)
  no_closure   walls after the closing corner get their own variables
  slope_only   no corner calibration, no closure
  fixed_scale  every s_w held at ODO_SCALE (the pre-Nov-29 model), closure on
  old_odo      as before Dec 13: calibration moves and backward walks from odometry with s_w (no CALMOVE / SBACK)
Map = wall lines -> corners (consecutive walls intersected) -> wall lengths and turns, compared
with the tape (x9_close conventions), with 1-sigma length errors from the covariance (Lambda^-1)
and NEES = mean (error / sigma)^2 over the walls (about 1 if the sigmas are honest).
"""
import argparse
import csv
import glob
import json
import math
import os

import numpy as np

import x9_close
from utils.contact_geometry import CONTACT_SIGMA
from utils import score as scoring
from utils.motion_model import sim_move, sim_table

ABLATIONS = {
    # Dec 18 (Sean): no slope prior by default; only the weak s_w - 1 (sigma 0.5) regulariser, stated in the paper
    'full': dict(cal=True, slope=False, closure=True, fixed=False),
    'no_cal': dict(cal=False, slope=False, closure=True, fixed=False),
    'with_slope': dict(cal=True, slope=True, closure=True, fixed=False),   # the old default (exp1 slope prior)
    'no_closure': dict(cal=True, slope=False, closure=False, fixed=False),
    'slope_only': dict(cal=False, slope=True, closure=False, fixed=False),
    'fixed_scale': dict(cal=False, slope=False, closure=True, fixed=True),
    'old_odo': dict(cal=True, slope=True, closure=True, fixed=False, CALMOVE=False, SBACK=False),
    'cal_s': dict(cal=True, slope=True, closure=True, fixed=False, CAL_S=True),   # Dec 13 default before: s priors on
    # Dec 13 (lap 3 on): no exp1 slope model, the walls' s from the lap itself only: the 'cont' moves of the front
    # calibrations' equal-move pairs and the wall-end sweep calibrations (edge_cal), s_w ~ shared mean
    'incal': dict(cal=True, slope=False, closure=True, fixed=False, INCAL=True),
    'incal_L': dict(cal=True, slope=False, closure=True, fixed=False, INCAL=True, CALL_LOSS=True),
    # Dec 19: MuJoCo motion model (sim/data/sim_motion_table.json) as the odometry mean and covariance, no s_w
    'sim_model': dict(cal=False, slope=False, closure=True, fixed=True, SIMODO=True, CALMOVE=False),
    # IK odometry with the legacy covariance and s held at 1
    'ik_fixed1': dict(cal=False, slope=False, closure=True, fixed=True, FIX1=True),
    # Same graph and whitening as sim_model, with the uncorrected translation mean.
    'ik_simcov': dict(cal=False, slope=False, closure=True, fixed=True, SIMODO=True, SIM_IK_MEAN=True, CALMOVE=False),
    'sim_frame': dict(cal=False, slope=False, closure=True, fixed=True, SIMODO=True, SIM_FRAMES=True, CALMOVE=False),
}


# noise model (mm, deg): from the X5 / X8 / X9 statistics
SIG_SIDE = 3.0          # side / A / P contact (X5 residual std 2.8)
SIG_FRONT = 5.0         # front contact (X8a residual std 5)
SIG_ODO_ALONG = 0.03    # share of the forward distance not explained by s_w (within-wall s 2-3 %)
SIG_ODO_BACK = 0.08     # extra for walking backward (different scale)
SIG_ODO_LAT = float(os.environ.get("BE_SIG_LAT", "0.15"))      # share of the forward distance, sideways (slip left after the EKF steering)
SIG_STRAFE = 0.30       # share of a strafe
SIG_ODO_MIN = 3.0
SIG_TURN_SHIFT = 25.0   # mm, turn shift (X3: 36-54 mm per right turn, compensated, scatter ~20)
SIG_GYRO = 0.3          # deg per segment + 1 % of the turn
SIG_CAL_MIN = 0.02      # floor on a corner calibration's sigma
SIG_CAL_ONE = 0.08      # a calibration with a single move
SIG_WEAK = 0.5
SIG_ODO_K = 1.3        # Dec 13: odometry sigmas x this (lap 1 NEES 2.3 / 0.46 at 1.0; one factor for both)
TOE_TURN_SIGMA = 30.0   # mm, initial uncertainty for unmodeled translations during turns
MAX_LIFT_CONTACT = 55   # side contacts from higher (wall-height) probes creep: not used


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def rot(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s], [s, c]])


# ---------------------------------------------------------------- loading
def load_run(folder):
    cfg = json.load(open(os.path.join(folder, 'config.json')))
    evs = [json.loads(l) for l in open(os.path.join(folder, 'events.jsonl')) if l.strip()]
    fpath = cfg.get('frames')
    if not fpath or not os.path.exists(os.path.join(folder, os.path.basename(fpath))):
        cands = [p for p in glob.glob(os.path.join(folder, '*.csv')) if os.path.basename(p)[:8].isdigit()]
        fpath = cands[0] if cands else None
    else:
        fpath = os.path.join(folder, os.path.basename(fpath))
    if fpath is None:
        raise SystemExit(f'{folder}: no frame log (<date>_<time>.csv)')
    cols = ('frame', 'vx', 'vy', 'w', 'odo_x', 'odo_y', 'odo_yaw', 'imu_yaw', 'ax', 'probe')
    data = {c: [] for c in cols}
    with open(fpath) as fh:
        for r in csv.DictReader(fh):
            try:
                vals = [float(r[c]) for c in cols]
            except (KeyError, ValueError, TypeError):
                continue
            for c, v in zip(cols, vals):
                data[c].append(v)
    F = {c: np.array(v) for c, v in data.items()}
    fmap = {}
    try:
        fmap = json.load(open(os.path.join(folder, 'frontend_map.json')))
    except FileNotFoundError:
        pass
    return cfg, evs, F, fmap


class Frames:
    def __init__(self, F):
        self.F = F
        self.n = len(F['frame'])
        self.idx = {int(f): i for i, f in enumerate(F['frame'])}
        yaw = F['imu_yaw'].copy()
        bad = np.isnan(yaw)
        if bad.any():                         # before the gyro bias is ready: commanded yaw
            yaw[bad] = F['odo_yaw'][bad]
        self.yaw = yaw

    def row(self, frame):
        """Row of this frame number, or of the nearest earlier one received."""
        if frame in self.idx:
            return self.idx[frame]
        fr = self.F['frame']
        k = int(np.searchsorted(fr, frame, side='right')) - 1
        return max(0, k)


# ---------------------------------------------------------------- problem
class Graph:
    def __init__(self):
        self.n = 0
        self.eps = []
        self.factors = []          # (idx array, fn(x_sub) -> residual array, sigma array, kind)

    def var(self, size, eps):
        i = self.n
        self.n += size
        self.eps += [eps] * size
        return list(range(i, i + size))

    def add(self, idx, fn, sigma, kind):
        self.factors.append((np.array(idx), fn, np.atleast_1d(np.array(sigma, float)), kind))

    def _linearize(self, x, eps):
        H = np.zeros((self.n, self.n))
        g = np.zeros(self.n)
        for idx, fn, sig, _ in self.factors:
            xs = x[idx]
            r0 = np.atleast_1d(fn(xs)) / sig
            J = np.empty((len(r0), len(idx)))
            for j in range(len(idx)):
                xp = xs.copy()
                xp[j] += eps[idx[j]]
                J[:, j] = (np.atleast_1d(fn(xp)) / sig - r0) / eps[idx[j]]
            H[np.ix_(idx, idx)] += J.T @ J
            g[idx] += J.T @ r0
        return H, g

    def solve(self, x0, iters=30, verbose=False):
        x = x0.copy()
        eps = np.array(self.eps)
        lam = 1e-6
        cost = self.cost(x)
        if not np.isfinite(cost):
            raise ValueError('initial factor graph cost is not finite')
        H, g = self._linearize(x, eps)
        for it in range(iters):
            damping = np.diag(np.diag(H) + 1e-9)
            while lam <= 1e6:
                try:
                    dx = np.linalg.solve(H + lam * damping, -g)
                except np.linalg.LinAlgError:
                    lam *= 10
                    continue
                xn = x + dx
                cn = self.cost(xn)
                if np.isfinite(cn) and cn <= cost:
                    break
                lam *= 10
            else:
                break
            step = np.max(np.abs(dx / np.maximum(eps * 1e3, 1e-9)))
            x, cost = xn, cn
            H, g = self._linearize(x, eps)
            lam = max(lam / 10, 1e-9)
            if verbose:
                print(f'    iter {it}: cost {cost:.1f}')
            if step < 1e-3:
                break
        self.H = H
        return x, cost

    def cost(self, x):
        c = 0.0
        for idx, fn, sig, _ in self.factors:
            r = np.atleast_1d(fn(x[idx])) / sig
            c += float(r @ r)
        return c

    def covariance(self):
        H = self.H
        return np.linalg.pinv(H + 1e-12 * np.eye(len(H)))


ENV = os.environ
# Dec 13 options (on by default; env BE_<NAME>=0/1 overrides, an ablation can set them too):
#   CALMOVE      calibration blocks: the motion between two calibration stops is the probe-measured
#                change of the end-wall gap (a displacement factor), not odometry. Lap 1 replay: odometry
#                over-counted every backward step by ~40 % (s_back 0.57-0.84 vs forward ~1.06).
#   SBACK        one backward walk scale s_back (prior SBACK0 0.75 +- 0.3) instead of the wall's s_w
#   GPARSE       side-G front probes (L-shaped, a86f986) as front contacts on the next wall
#   TURN_FILTER  drop contacts taken during a turn except the last KEEP_LAST (the accepted A/P + L)
#   STRAFE       strafe scales as variables (off: STRAFE_SCALE_L/_R)
# CAL_S off (Dec 13): the corner calibrations' s_fwd (short walks next to the end wall) came out ~0.95 where the
# walls need ~1.15; as priors on the wall scale they made 3 of 3 runs worse (lap1 r1 13.4 -> 14.5 %, lap1 r2
# 2.0 -> 2.7, lap2 r1 14.4 -> 17.0). The calibration blocks still count as displacement factors (CALMOVE).
OPT_DEFAULTS = dict(CALMOVE=True, SBACK=True, GPARSE=True, TURN_FILTER=True, STRAFE=False, CAL_S=False, INCAL=False, CALL_LOSS=False, SHIFT_BIG=False, COV2=False, OBL_SIG=False, SQUARED=False, TOUCH_DROP=False, SWEEP=False, SHIFT_EST=False)
SIG_INCAL_ONE = 0.08    # one in-lap scale estimate (pair cont: 25 mm moves, gap sd ~3 mm; edge: ~55 mm, sweep ~2 mm)
SIG_INCAL_MIN = 0.03
SIG_INCAL_OBLIQUE = 0.06
SIG_S_MEAN = 0.10       # incal: each wall's s around the lap's shared mean s_bar (free)
_ABL = {}


def flag(k):
    if k in _ABL:
        return bool(_ABL[k])
    if 'BE_' + k in ENV:
        return ENV['BE_' + k] not in ('0', '')
    return OPT_DEFAULTS.get(k, False)

def logged_translations(events, frames):
    """Map complete logged translations to (start row, end row, action, body odometry)."""
    for event in events:
        if event.get('ev') != 'motion_end' or event.get('action') not in ('walk', 'back', 'strafe'):
            continue
        start, end, odo = event.get('start_frame'), event.get('end_frame'), event.get('odo_mm')
        if start is None or end is None or odo is None or start >= end or not np.isfinite(odo).all():
            continue
        a, b = np.searchsorted(frames, [start, end])
        if b < len(frames) and frames[a] == start and frames[b] == end:
            yield int(a), int(b), event['action'], odo


def provisional_side_frames(events, line_tolerance):
    """Exclude search contacts, retaining the stationary triplet that verified an accepted wall."""
    provisional = set()
    burst = []
    accepted = []
    aligning = False
    last_side_frame = None
    for event in events:
        kind = event.get('ev')
        if kind == 'turn_start':
            aligning = True
            last_side_frame = None
            burst, accepted = [], []
        elif kind == 'turn_abort':
            aligning = False
        elif kind == 'corner' and aligning:
            aligning = False
            provisional.discard(last_side_frame)
            provisional.difference_update(accepted)
        elif aligning and kind == 'motion_start':
            burst.clear()
        elif aligning and kind == 'step':
            step = event.get('step_ev')
            if step == 'turn_step':
                accepted = []
            elif step in ('turn_line', 'turn_confirm', 'side_transition_confirmed'):
                offset = event.get('off')
                triplet = burst[-3:]
                # side_transition_confirmed is emitted only after sample_side_line()
                # has checked the middle toe against A/P at this stop.
                if ((step == 'side_transition_confirmed' or offset is not None and abs(offset) <= line_tolerance)
                        and [side for side, frame in triplet] == ['A', 'P', 'L']):
                    accepted = [frame for side, frame in triplet]
        elif aligning and kind == 'probe' and event.get('side') in ('A', 'P', 'L'):
            side, frame = event['side'], event.get('frame')
            if event.get('contact') and event.get('contact_point') is not None:
                burst.append((side, frame))
            else:
                burst.clear()
            provisional.add(frame)
            if side == 'L':
                last_side_frame = frame if event.get('contact') else None
    return provisional


def wall_trial_frames(evs):
    """Wall start frames and intervals containing discarded trial contacts."""
    # Keep the motion through a rejected trial, but omit its tentative wall contacts.
    ts, aborted = [], []
    for e in evs:
        if e.get('ev') == 'turn_start' and e['frame'] is not None:
            ts.append(e['frame'])
        elif e.get('ev') == 'turn_abort' and ts and e['frame'] is not None:
            aborted.append((ts.pop(), e['frame']))
        elif (e.get('ev') == 'step' and e.get('step_ev') == 'lap_stop'
              and e.get('discard_heading_after_frame') is not None and e.get('frame') is not None):
            # The first frame belongs to the stop before the heading check.
            aborted.append((e['discard_heading_after_frame'] + 1, e['frame']))
    return ts, aborted


def associate_transition_contacts(stops, headings, translation_epochs, confirmed, wmap):
    """Check the last multi-toe observations before each confirmed wall change.

    The wall counter advances when the controller decides to turn. At a shallow
    corner, the side foot can already be touching the outgoing wall. Compare
    the measured orientation and position of a stop with the first observed
    line on each visit. A single side reading cannot distinguish the faces.
    """
    visits = {}
    for stop, heading, epoch in zip(stops, headings, translation_epochs):
        by_visit = {}
        for contact in stop['contacts']:
            if 'side_visit' in contact:
                by_visit.setdefault(contact['side_visit'], []).append(contact)
        for visit, contacts in by_visit.items():
            sites = {}
            for c in contacts:
                sites.setdefault(c['side'], []).append(c['f'])
            if len(sites) < 2:
                continue
            # Repeated taps at the same commanded toe position do not extend
            # the baseline or constitute independent evidence for a new face.
            toes = np.array([np.mean(taps, axis=0) for taps in sites.values()])
            if np.ptp(toes[:, 0]) < 2 * CONTACT_SIGMA:
                continue
            # During a turn in place the gyro is enough to express toe offsets
            # at consecutive stops in the same axes. No odometry scale enters.
            rotation = rot(heading)
            points = toes @ rotation.T
            center = points.mean(axis=0)
            centered = points - center
            _, _, axes = np.linalg.svd(centered, full_matrices=False)
            normal = axes[-1]
            # Mixed faces or an inconsistent set of repeated toe positions
            # cannot supply a reference direction for either wall.
            all_toes = np.array([c['f'] for c in contacts])
            if epoch is None or np.max(np.abs((all_toes @ rotation.T - center) @ normal)) > CONTACT_SIGMA:
                normal = None
            visits.setdefault(visit, []).append((contacts, center, centered, normal, epoch))

    reassigned = []
    for incoming in sorted(confirmed):
        old = visits.get(incoming - 1, [])
        new = visits.get(incoming, [])
        if len(old) < 2 or not new:
            continue
        old_normal = old[0][3]
        _, new_center, _, new_normal, new_epoch = new[0]
        if old_normal is None or new_normal is None:
            continue
        for contacts, center, centered, normal, epoch in reversed(old[1:]):
            if normal is None or epoch != new_epoch:
                break
            old_errors = centered @ old_normal
            new_errors = centered @ new_normal
            # Direction evidence must discriminate the hypotheses by 2 sigma.
            # Also demand that the estimated contact region reaches the new line.
            if (old_errors @ old_errors - new_errors @ new_errors <= (2 * CONTACT_SIGMA)**2
                    or np.max(np.abs(new_errors)) > CONTACT_SIGMA
                    or abs((center - new_center) @ new_normal) > 3 * CONTACT_SIGMA):
                break
            for c in contacts:
                c['wall'] = wmap(incoming)
                reassigned.append(c['frame'])
    return reassigned


def build(cfg, evs, F, fmap, abl, verbose=False, end_stop=False):
    _ABL.clear()
    _ABL.update({k: v for k, v in abl.items() if k.isupper()})
    fr = Frames(F)
    rc = cfg.get('robot', {})
    toe_model = cfg.get('probe_model') == 'toe'
    toe_odometry = toe_model and flag('SIMODO')
    reference = cfg.get('yaw_reference')
    if toe_model and reference:
        # Replay the exact continuous, piecewise-linear bias correction used online.
        segments = [dict(reference, offset_deg=0.0)] + [e for e in evs if e.get('ev') == 'yaw_rate']
        for i, segment in enumerate(segments):
            frame0 = segment['frame0']
            use = F['frame'] >= frame0
            if i + 1 < len(segments):
                use &= F['frame'] < segments[i+1]['frame0']
            use &= np.isfinite(F['imu_yaw'])
            fr.yaw[use] -= segment['offset_deg'] + segment['rate_dpm'] * (F['frame'][use] - frame0) / 3000.0
    gait = (cfg.get('args') or {}).get('gait') or 'tripod'      # runs before Dec 15 16:13 walked tripod
    SIMT = sim_table(gait) if flag('SIMODO') else None
    calls = ({a: (b, action, odo) for a, b, action, odo in logged_translations(evs, F['frame'])}
             if SIMT is not None and not flag('SIM_FRAMES') else {})
    sim_calls_used = 0
    side_y = cfg.get('x9', {}).get('SIDE_Y', 260.4)
    l1x, l1y = cfg.get('x8', {}).get('L1_X', 225.5), cfg.get('x9', {}).get('L1_Y', 130.2)
    p_slope, p_off = rc.get('PROBE_SLOPE', 0.89), rc.get('PROBE_OFFSET', 20.0)
    pdx = rc.get('PROBE_DX', 60.0)
    gains = cfg.get('probe_gain') or {'front': {'a': 1.0, 'b': 27.0}}
    fa, fb = gains['front']['a'], gains['front']['b']
    sm = cfg.get('slope_model') or {'A': 1.03, 'B': 0.16, 'sigma': 0.06}
    sl, sr = rc.get('STRAFE_SCALE_L', 0.6), rc.get('STRAFE_SCALE_R', 0.83)
    shift_r = [0.0, 0.0] if toe_odometry else rc.get('TURN_SHIFT_R', [-37.5, -50.0])
    odo_fixed = 1.0 if (flag('FIX1') or flag('SIMODO')) else rc.get('ODO_SCALE', 0.955)

    # loop closure: wall index mapping
    closed = [e for e in evs if e.get('ev') == 'loop_closed']
    m = closed[0]['corners'] if closed else None

    def wmap(w):
        if abl['closure'] and m is not None and w >= m - 1:
            return w - (m - 1)
        return w

    ts, aborted = wall_trial_frames(evs)

    def wall_at(frame):
        return int(np.searchsorted(np.array(ts), frame, side='right')) if ts else 0

    # ---- contacts (not from calibration blocks)
    probes = [e for e in evs if e.get('ev') == 'probe' and not e.get('drift_observation') and not e.get('side_witness')
              and e.get('frame') is not None
              and not any(start <= e['frame'] <= end for start, end in aborted)]
    if toe_model:
        tentative = provisional_side_frames(evs, cfg.get('x9', {}).get('TURN_LINE', 6.0))
        probes = [e for e in probes if e.get('frame') not in tentative
                  or e.get('side') not in ('A', 'P', 'L')]
    sweep_past = {}                      # SWEEP: S probe frame -> the toe's x behind the body centre (mm)
    _last_s = None
    for e in evs:
        if e.get('ev') == 'probe' and e.get('side') == 'S':
            _last_s = e.get('frame') if e.get('contact') else None
        elif e.get('ev') == 'step' and e.get('step_ev') == 'sweep' and e.get('state') == 'end' and _last_s is not None:
            if e.get('past') is not None:
                sweep_past[_last_s] = float(e['past'])
            _last_s = None
    contacts = []
    skip = set()
    for i, e in enumerate(probes):
        if i in skip or not e['contact'] or e.get('cal'):
            continue
        s = e['side']
        if s in ('L', 'A', 'P'):
            if (e.get('lift') or 50) > MAX_LIFT_CONTACT:
                continue
            if flag('TOUCH_DROP') and (e.get('ext') or 0.0) < 1.0:
                continue        # the toe touched at once: the leg started in contact, the gap is only an upper bound
            if toe_model:
                if e.get('contact_point') is None:
                    continue
                f, sig = e['contact_point'][:2], CONTACT_SIGMA
            else:
                g = (e['ext'] - p_off) / p_slope
                x = {'L': 0.0, 'A': pdx, 'P': -pdx}[s]
                f, sig = (x, side_y + g), SIG_SIDE
            contacts.append(dict(frame=e['frame'], wall=wmap(e['wall']), f=f, sig=sig, side=s,
                                 side_visit=e['wall']))
        elif s == 'S' and flag('SWEEP'):
            # convex-corner sweep: the toe touched the END FACE (= the next wall) `past` mm behind the body
            # centre, just beyond the old wall line (x8_follow.sweep: body (-past, SIDE_Y + gap + ~25))
            past = sweep_past.get(e['frame'])
            if past is not None:
                f = e.get('contact_point') if toe_model else (-past, side_y + 25.0)
                if f is not None:
                    contacts.append(dict(frame=e['frame'], wall=wmap(e['wall'] + 1), f=f[:2],
                                         sig=float(ENV.get('SIG_SWEEP', str(CONTACT_SIGMA if toe_model else 5))), side='S'))
        elif not toe_model and s == 'G' and flag('GPARSE'):
            nxt = probes[i + 1] if i + 1 < len(probes) else None
            if nxt and nxt['side'] == 'G' and not nxt.get('cal') and nxt.get('reach') == e.get('reach'):
                skip.add(i + 1)
                if nxt['contact']:
                    fwd = nxt.get('reach') or 75.0
                    ext = nxt['ext']
                    if ext > fwd + 1.0:
                        f = (l1x + fwd, l1y + max(0.0, ext - fwd - 13.0))
                    else:
                        f = (l1x + (ext - fb) / fa, l1y)
                    contacts.append(dict(frame=nxt['frame'], wall=wmap(e['wall'] + 1), f=f, sig=8.0, side='G'))
        elif not toe_model and s == 'F':
            nxt = probes[i + 1] if i + 1 < len(probes) else None
            if nxt and nxt['side'] == 'F' and not nxt.get('cal'):
                skip.add(i + 1)
                if nxt['contact']:          # confirmed by the second probe: use the second
                    g = (nxt['ext'] - fb) / fa
                    contacts.append(dict(frame=nxt['frame'], wall=wmap(e['wall'] + 1), f=(l1x + g, l1y),
                                         sig=SIG_FRONT, side='F'))
    if toe_model:
        for e in evs:
            if e.get('ev') != 'front_contact' or e.get('probe_frame') is None or e.get('cal'):
                continue
            contacts.append(dict(frame=e['probe_frame'], wall=wmap(e['observed_wall']), f=e['contact_point'][:2],
                                 sig=CONTACT_SIGMA, side=e['side']))
    # R3 rear line (probe 'B'): the run's config line, or BE_R3A / BE_R3B (Dec 13: lap 2 ran with the L3 line
    # 0.62 copied to R3; the forward moves of its rear blocks against the front blocks give a ~1.30)
    r3 = (gains.get('rear_r3') or gains.get('rear') or {}) if isinstance(gains, dict) else {}
    r3a = float(os.environ.get('BE_R3A', r3.get('a', 0) or 0)) or None
    r3b = float(os.environ.get('BE_R3B', r3.get('b', 14.04)))
    r3a_run = float(r3.get('a', 0) or 0) or None
    r3_walls = {e['wall'] for e in evs if e.get('ev') == 'cal_stop' and e.get('probe') == 'B' and 'wall' in e}
    if flag('CALMOVE'):
        for e in evs:
            if e.get('ev') != 'cal_stop' or not e.get('contact') or e.get('frame_') is None or e.get('gap') is None:
                continue
            if e.get('probe') == 'B' and r3a and e.get('ext') is not None:
                e = dict(e, gap=(e['ext'] - r3b) / r3a)
            if e['side'] == 'F':
                contacts.append(dict(frame=e['frame_'], wall=wmap(e['wall'] + 1), f=(l1x + e['gap'], l1y),
                                     sig=SIG_FRONT, side='CF', cw=e['wall']))
            elif e['side'] == 'R':
                contacts.append(dict(frame=e['frame_'], wall=wmap(e['wall'] - 1), f=(-l1x - e['gap'], l1y),
                                     sig=SIG_FRONT, side='CR', cw=e['wall']))
    if flag('TURN_FILTER'):
        win = []
        tsf = [e for e in evs if e.get('ev') == 'corner' or
               (e.get('ev') == 'turn_start' and e.get('frame') in ts)]
        st = None
        for e in tsf:
            if e['ev'] == 'turn_start': st = e['frame']
            elif st is not None and e.get('frame') is not None: win.append((st, e['frame'])); st = None
        keep = int(os.environ.get('KEEP_LAST', '3'))
        drop = set()
        for a, b in win:
            inside = [c for c in contacts if a <= c['frame'] <= b and
                      (not toe_model or c.get('side_visit', wall_at(a)) == wall_at(a))]
            for c in inside[:-keep] if keep else inside: drop.add(id(c))
        contacts = [c for c in contacts if id(c) not in drop]
    contacts.sort(key=lambda c: c['frame'])
    if len(contacts) < 3:
        raise SystemExit('fewer than 3 usable contacts in this log')

    # ---- stops: one pose per contact frame, merged while the robot did not move
    stops = []
    for c in contacts:
        r = fr.row(c['frame'])
        if stops:
            r0 = stops[-1]['row']
            still = (abs(F['odo_x'][r] - F['odo_x'][r0]) + abs(F['odo_y'][r] - F['odo_y'][r0]) < 0.5
                     and abs(fr.yaw[r] - fr.yaw[r0]) < 0.3)
            if still:
                stops[-1]['contacts'].append(c)
                continue
        stops.append(dict(row=r, frame=c['frame'], contacts=[c]))
    if end_stop and fr.n - 1 > stops[-1]['row']:   # utils.stitch: a pose where the robot really stopped
        stops.append(dict(row=fr.n - 1, frame=int(F['frame'][-1]), contacts=[]))

    reassigned = []
    if toe_model:
        confirmed = {e['wall'] for e in evs if e.get('ev') == 'corner' and 'wall' in e}
        rows = [st['row'] for st in stops]
        translation = np.cumsum((np.abs(F['vx']) > 1e-3) | (np.abs(F['vy']) > 1e-3))
        # Legacy stop grouping uses net pose change. A return to the same
        # command pose can contain a translation between its first/last taps.
        epochs = [translation[row] if all(translation[fr.row(c['frame'])] == translation[row]
                                          for c in st['contacts']) else None
                  for st, row in zip(stops, rows)]
        reassigned = associate_transition_contacts(stops, np.radians(fr.yaw[rows]), epochs, confirmed, wmap)

    # ---- motion between consecutive stops
    corner_at = {e['wall']: e['corner_deg'] for e in evs if e.get('ev') == 'corner' and 'wall' in e}
    # SQUARED: rear_block turns the body square to the old wall for the rear calibration, so its rear gap
    # does not change with a sideways move there (cot = 0), until that calibration ends
    squared = []
    if flag('SQUARED'):
        sq0 = None
        for e in evs:
            if e.get('ev') == 'rear_square' or e.get('step_ev') == 'rear_square':
                sq0 = e.get('frame')
            elif sq0 is not None and e.get('ev') in ('cal_result', 'cal_skipped') and e.get('cal', e.get('side')) in ('R', None):
                squared.append((sq0, e.get('frame')))
                sq0 = None
    def is_sq(fr_):
        return any(a <= fr_ <= (b if b is not None else 1 << 60) for a, b in squared)
    segs = []
    for a_, b_ in zip(stops, stops[1:]):
        ia, ib = a_['row'], b_['row']
        u = {}                               # wall -> [fwd x, fwd y, |fwd|, |back|]
        strafe = np.zeros(2)
        strL = np.zeros(2); strR = np.zeros(2)
        callF = np.zeros(2); callB = np.zeros(2)   # CALL_LOSS: sum of the unit heading at each walk call's start
        big_right = 0.0                             # SHIFT_BIG: deg of right turns made in single turns >= 45 deg
        small_right = 0.0                           # SHIFT_EST: deg of right turns made in smaller steps (> 3 deg)
        Msig = np.zeros((2, 2))                     # COV2: sum of each move's sigma matrix, rotated to its heading
        simU = np.zeros(2); Msim = np.zeros((2, 2))  # SIMODO: sim mean move and covariance, segment frame
        chunk, chunk_still = 0.0, 0
        lat_tot = 0.0
        y0 = fr.yaw[ia]
        turn_max = 0.0
        call_end = ia
        for t in range(ia + 1, ib + 1):
            dxw = F['odo_x'][t] - F['odo_x'][t - 1]
            dyw = F['odo_y'][t] - F['odo_y'][t - 1]
            oy = math.radians(F['odo_yaw'][t - 1])
            bx = math.cos(oy) * dxw + math.sin(oy) * dyw
            by = -math.sin(oy) * dxw + math.cos(oy) * dyw
            d = math.radians(fr.yaw[t - 1] - y0)
            c, s = math.cos(d), math.sin(d)
            walking = abs(F['vx'][t]) > 1e-3 or abs(bx) > abs(by)
            if flag('ROTD') and walking and bx > 0:   # motion keeps the commanded length, steered along the heading
                bx, by = math.hypot(bx, by), 0.0
            if ENV.get('BE_CALLC') and F['vx'][t] > 1e-3 and F['vx'][t - 1] <= 1e-3:
                bx += float(ENV['BE_CALLC'])           # fixed extra travel per forward walk call (mm)
            if SIMT is not None and t > call_end:
                # Whole calls are valid factors only when both endpoints are
                # inside this segment. Old and incomplete logs replay by frame.
                call = calls.get(t - 1)
                if call is not None and call[0] <= ib:
                    call_end, action, odo = call
                    mu_, cv_ = sim_move(SIMT, *odo, action=action)
                    simU += rot(d) @ (odo if flag('SIM_IK_MEAN') else mu_)
                    Msim += rot(d) @ cv_ @ rot(d).T
                    sim_calls_used += 1
                elif abs(bx) > 1e-6 or abs(by) > 1e-6:
                    mu_, cv_ = sim_move(SIMT, bx, by) if (walking or abs(bx) >= abs(by)) else sim_move(SIMT, 0.0, by)
                    simU += rot(d) @ ([bx, by] if flag('SIM_IK_MEAN') else mu_)
                    Msim += rot(d) @ cv_ @ rot(d).T
            if abs(F['vx'][t]) > 1e-3 and abs(F['vx'][t - 1]) <= 1e-3:     # a walk call starts here
                if F['vx'][t] > 0:
                    callF += (c, s)
                else:
                    callB += (c, s)
            if abs(bx) > 1e-6 and walking:
                w = wmap(wall_at(F['frame'][t]))
                v = u.setdefault(w, [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
                if bx > 0 or not flag('SBACK'):
                    v[0] += c * bx
                    v[1] += s * bx
                else:
                    v[4] += c * bx
                    v[5] += s * bx
                v[2 if bx > 0 else 3] += abs(bx)
                sa = SIG_ODO_ALONG + (SIG_ODO_BACK if bx < 0 else 0.0)
                Rm = np.array([[c, -s], [s, c]])
                Msig += abs(bx) * (Rm @ np.diag([sa, SIG_ODO_LAT]) @ Rm.T)
            elif abs(by) > 1e-6:
                k = sl if by > 0 else sr
                strafe += k * np.array([-s * by, c * by])
                if by > 0: strL += np.array([-s * by, c * by])
                else: strR += np.array([-s * by, c * by])
                lat_tot += abs(by)
                Rm = np.array([[c, -s], [s, c]])
                Msig += abs(by) * (Rm @ np.diag([SIG_STRAFE * 0.5, SIG_STRAFE]) @ Rm.T)
            turn_max = max(turn_max, abs(fr.yaw[t] - y0))
            # one in-place turn = yaw change with no translation, pauses < 0.15 s allowed (as the robot's turn()
            # with its settle correction); the robot undoes the shift only after turns >= 45 deg (TURN_COMP_MIN)
            trans = abs(F['vx'][t]) > 1e-3 or abs(F['vy'][t]) > 1e-3
            if abs(F['w'][t]) > 1e-3:
                chunk += fr.yaw[t] - fr.yaw[t - 1]
                chunk_still = 0
            else:
                chunk_still += 1
            if trans or chunk_still > 7 or t == ib:
                if chunk <= -45.0:
                    big_right += -chunk
                elif chunk < -3.0:
                    small_right += -chunk
                chunk = 0.0
        dyaw = fr.yaw[ib] - fr.yaw[ia]
        ov = None
        cot = 0.0
        def cg(st):
            for c in st['contacts']:
                if c['side'] == 'CF': return 'F', c['f'][0] - l1x, c['cw']
                if c['side'] == 'CR': return 'R', -c['f'][0] - l1x, c['cw']
            return None
        ga, gb = cg(a_), cg(b_)
        if ga and gb and ga[0] == gb[0] and abs(dyaw) < 5:
            # forward move from the end-wall gap; on an oblique end wall (corner turn c) a sideways move l
            # (strafes in this segment, + = left) also changes the gap by -l*cot|c| (front and rear alike)
            c_ = corner_at.get(ga[2] + 1 if ga[0] == 'F' else ga[2])
            cot = 1.0 / math.tan(math.radians(abs(c_))) if c_ is not None and 35 <= abs(c_) <= 150 else 0.0
            if ga[0] == 'R' and is_sq(a_['frame']) and abs(float(strafe[1])) > 5.0:
                # squared to the old wall, the cot|c| term does not hold, and the real squaring is not exact
                # (lap 2: a 38 mm strafe moved the rear gap by ~20 mm): no gap move across this strafe
                ga = None
            lat = float(strafe[1])
            if ga is not None:
                ov = (ga[1] - gb[1] - lat * cot) if ga[0] == 'F' else (gb[1] - ga[1] + lat * cot)
        segs.append(dict(u=u, strafe=strafe, strL=strL, strR=strR, lat=lat_tot, dyaw=dyaw, turned=turn_max >= 45.0, ov=ov,
                         callF=callF, callB=callB, big_right=big_right, small_right=small_right, Msig=Msig, cot=cot,
                         simU=simU, Msim=Msim))

    # ---- wall slopes from the follower's walk rows
    slopes = {}
    for e in evs:
        if e.get('ev') == 'step' and e.get('step_ev') == 'walk' and e.get('slope') is not None and not e.get('cal'):
            slopes.setdefault(wmap(e['wall']), []).append(e['slope'])

    # ---- variables
    G = Graph()
    P = [G.var(3, 1e-3) for _ in stops]           # px, py (mm), psi (rad)
    walls = sorted({c['wall'] for c in contacts if c['side'] not in ('CF', 'CR')})
    scale_walls = sorted({w for sg in segs for w in sg['u']} | set(walls))
    WL = {w: G.var(2, 1e-6) for w in walls}       # alpha (rad), d (mm): eps per var below
    for w in walls:
        G.eps[WL[w][1]] = 1e-3
    S = {w: G.var(1, 1e-6)[0] for w in scale_walls}
    SB = G.var(1, 1e-6)[0]
    SL_, SR_ = G.var(1, 1e-6)[0], G.var(1, 1e-6)[0]
    LF, LB = G.var(1, 1e-4)[0], G.var(1, 1e-4)[0]   # CALL_LOSS: mm lost at the start of every walk call
    SHB, SHS = G.var(2, 1e-3), G.var(2, 1e-3)       # SHIFT_EST: body shift per 90 deg right turn, single / stepped
    lf0, lb0 = float(ENV.get('LF0', '10')), float(ENV.get('LB0', '10'))
    if not flag('CALL_LOSS'):
        lf0 = lb0 = 0.0
    sback0 = 1.0 if toe_odometry else float(ENV.get('SBACK_FIX', ENV.get('SBACK0', '0.75')))
    sl0, sr0 = (float(ENV.get('SL_FIX', sl)), float(ENV.get('SR_FIX', sr)))

    # ---- initial values: dead reckoning with the prior scales
    x0 = np.zeros(G.n)
    s0 = {}
    for w in scale_walls:
        th = np.mean(slopes[w]) if slopes.get(w) else 0.0
        s0[w] = odo_fixed if abl['fixed'] else sm['A'] + sm['B'] * th
        x0[S[w]] = s0[w]
    x0[SB], x0[SL_], x0[SR_] = sback0, sl0, sr0
    x0[LF], x0[LB] = lf0, lb0
    shs0 = [float(v) * float(ENV.get('SHS0_K', '0.5')) for v in shift_r]
    x0[SHB[0]], x0[SHB[1]] = shift_r
    x0[SHS[0]], x0[SHS[1]] = shs0
    p = np.zeros(2)
    psi = math.radians(fr.yaw[stops[0]['row']])
    for k, st in enumerate(stops):
        x0[P[k]] = [p[0], p[1], psi]
        if k < len(segs):
            sg = segs[k]
            loc = sum((s0[w] * np.array(v[:2]) + sback0 * np.array(v[4:6]) for w, v in sg['u'].items()), np.zeros(2))
            loc = loc + (sl0 * sg['strL'] + sr0 * sg['strR'] if flag('STRAFE') else sg['strafe'])
            loc = loc - lf0 * sg['callF'] + lb0 * sg['callB']
            if flag('CALMOVE'):
                def cg(st):
                    for c in st['contacts']:
                        if c['side'] == 'CF': return 'F', c['f'][0] - l1x
                        if c['side'] == 'CR': return 'R', -c['f'][0] - l1x
                    return None
                ga, gb = cg(stops[k]), cg(stops[k + 1])
                if ga and gb and ga[0] == gb[0] and abs(sg['dyaw']) < 5:
                    dx = (ga[1] - gb[1]) if ga[0] == 'F' else (gb[1] - ga[1])
                    loc = np.array([dx, loc[1]])
            if toe_odometry:
                loc = sg['simU']
            p = p + rot(psi) @ loc
            psi = psi + math.radians(sg['dyaw'])
    fm_walls = {w['n']: w for w in (fmap.get('walls') or [])}
    for w in walls:
        cs = [(k, c) for k, st in enumerate(stops) for c in st['contacts']
              if c['wall'] == w and c['side'] not in ('CF', 'CR')]
        yaw = None
        for raw_w, fw in fm_walls.items():
            if wmap(raw_w) == w and fw.get('yaw') is not None:
                yaw = math.radians(fw['yaw'])
                break
        if yaw is None:
            yaw = x0[P[cs[0][0]][2]]
        al = yaw + math.pi / 2                     # wall on the left: normal = heading + 90
        pts = []
        for k, c in cs:
            px, py, ps = x0[P[k]]
            q = np.array([px, py]) + rot(ps) @ np.array(c['f'])
            pts.append(q)
        nvec = np.array([math.cos(al), math.sin(al)])
        x0[WL[w]] = [al, float(np.mean([nvec @ q for q in pts]))]

    # ---- factors
    st0 = P[0]
    psi0 = x0[st0[2]]
    G.add(st0, lambda v, psi0=psi0: np.array([v[0], v[1], 10 * wrap(v[2] - psi0)]), [1.0, 1.0, 10 * 1e-3], 'anchor')
    for k, sg in enumerate(segs):
        ws = sorted(sg['u'])
        idx = P[k] + P[k + 1] + [S[w] for w in ws] + [SB, SL_, SR_, LF, LB] + SHB + SHS
        U = [np.array(sg['u'][w][:2]) for w in ws]
        UB = sum((np.array(sg['u'][w][4:6]) for w in ws), np.zeros(2))
        stL, stR = sg['strL'], sg['strR']
        use_str = flag('STRAFE')
        fwd = sum(sg['u'][w][2] for w in ws)
        back = sum(sg['u'][w][3] for w in ws)
        sx = SIG_ODO_MIN + SIG_ODO_ALONG * fwd + SIG_ODO_BACK * back + SIG_STRAFE * sg['lat'] * 0.5
        sy = SIG_ODO_MIN + SIG_ODO_LAT * (fwd + back) + SIG_STRAFE * sg['lat']
        turned, dyaw = sg['turned'], sg['dyaw']
        sts = 0.0
        if turned:
            sts = SIG_TURN_SHIFT if dyaw < 0 or not flag('SHIFT_BIG') else float(ENV.get('SIG_SHIFT_L', '10'))
            if toe_odometry:
                sts = TOE_TURN_SIGMA
            elif flag('SHIFT_EST'):
                sts = float(ENV.get('SIG_SHIFT_EST', '12'))
            sx, sy = math.hypot(sx, sts), math.hypot(sy, sts)
        strafe = sg['strafe']

        kk = float(ENV.get('SIGK', str(SIG_ODO_K)))
        sx, sy = sx * kk, sy * kk
        def odo(v, U=U, n=len(ws), strafe=strafe, turned=turned, dyaw=dyaw, UB=UB, stL=stL, stR=stR, use_str=use_str,
                cF=sg['callF'], cB=sg['callB'], big_right=sg['big_right'], small_right=sg['small_right']):
            pa, psa, pb, psb = v[0:2], v[2], v[3:5], v[5]
            pred = (v[6 + n + 1] * stL + v[6 + n + 2] * stR) if use_str else strafe.copy()
            pred = pred + v[6 + n] * UB - v[6 + n + 3] * cF + v[6 + n + 4] * cB
            for j in range(n):
                pred = pred + v[6 + j] * U[j]
            if flag('SHIFT_EST'):
                pred = pred + v[6 + n + 5:6 + n + 7] * (big_right / 90.0) + v[6 + n + 7:6 + n + 9] * (small_right / 90.0)
            elif turned and dyaw < 0:               # right turn: the body centre shifts (x3_odo)
                k_ = (big_right / 90.0) if flag('SHIFT_BIG') else abs(dyaw) / 90.0
                # the shift is not in the commanded odometry; the follower's walk back (undo_turn_shift)
                # is, so the two cancel when the shift is as calibrated
                pred = pred + np.array(shift_r) * k_
            return rot(psa).T @ (pb - pa) - pred
        if flag('CALMOVE') and sg['ov'] is not None:
            def odo2(v, dx=sg['ov'], odo=odo):
                r = odo(v)
                pa, psa, pb = v[0:2], v[2], v[3:5]
                return np.array([(rot(psa).T @ (pb - pa))[0] - dx, r[1]])
            # on an oblique end wall the probe gap also moves by (sideways slip) x cot|c|: widen the sigma
            sov = 4.0 + (SIG_ODO_LAT * sg['cot'] * (fwd + back) if flag('OBL_SIG') else 0.0)
            G.add(idx, odo2, [sov, sy], 'odo')
        elif flag('SIMODO'):
            def odo_s(v, mu=sg['simU'], turned=turned, dyaw=dyaw, big_right=sg['big_right']):
                pa, psa, pb = v[0:2], v[2], v[3:5]
                pred = mu.copy()
                if turned and dyaw < 0:
                    pred = pred + np.array(shift_r) * (abs(dyaw) / 90.0)
                return rot(psa).T @ (pb - pa) - pred
            iso = SIG_ODO_MIN ** 2 + ((sts if turned else 0.0) ** 2)
            Wm = np.linalg.inv(np.linalg.cholesky(float(ENV.get('SIM_COVK', '1')) * sg['Msim'] + iso * np.eye(2)))
            G.add(P[k] + P[k + 1], lambda v, o=odo_s, Wm=Wm: Wm @ o(v), [1.0, 1.0], 'odo')
        elif flag('COV2'):
            # Dec 13 sim: a segment with a turn (convex corner: ~700 mm forward, a 90 deg turn, more forward)
            # had sx/sy split in the frame BEFORE the turn, so the walk along the NEW wall got the 15 % lateral
            # sigma (~17 cm) and the lap's misclosure piled up in E and F. Each move's along/lateral sigma is
            # now rotated to its own heading (fully correlated within the segment, as sx/sy were).
            iso = SIG_ODO_MIN ** 2 + ((sts if turned else 0.0) ** 2)
            Sg = (kk ** 2) * (sg['Msig'] @ sg['Msig'].T + iso * np.eye(2))
            Wm = np.linalg.inv(np.linalg.cholesky(Sg))
            G.add(idx, lambda v, odo=odo, Wm=Wm: Wm @ odo(v), [1.0, 1.0], 'odo')
        else:
            G.add(idx, odo, [sx, sy], 'odo')
        sgy = math.radians(SIG_GYRO + 0.01 * abs(dyaw))
        G.add([P[k][2], P[k + 1][2]], lambda v, d=math.radians(dyaw): wrap(v[1] - v[0] - d), sgy, 'gyro')
    for k, st in enumerate(stops):
        for c in st['contacts']:
            f = np.array(c['f'])

            def con(v, f=f):
                q = v[0:2] + rot(v[2]) @ f
                return math.cos(v[3]) * q[0] + math.sin(v[3]) * q[1] - v[4]
            if c['side'] in ('CF', 'CR'):          # calibration stops: displacement only, not line contacts
                continue
            G.add(P[k] + WL[c['wall']], con, c['sig'], 'contact')
    n_slope = n_cal = 0
    if toe_odometry or 'SBACK_FIX' in ENV or not flag('SBACK'):
        G.add([SB], lambda v, s=sback0: v[0] - s, 1e-4, 'fixed')
    else:
        G.add([SB], lambda v, s=sback0: v[0] - s, float(ENV.get('SBACK_SIG', '0.3')), 'sback')
    if flag('SHIFT_EST'):
        # the turn shift is estimated in the lap: the single-turn value has the x3_odo calibration as its
        # prior, the stepped-turn value (corners turned in <= 30 deg steps with A/P) is not known
        sgb, sgs = float(ENV.get('SHB_SIG', '25')), float(ENV.get('SHS_SIG', '40'))
        G.add(SHB, lambda v, m=np.array(shift_r, float): v - m, [sgb, sgb], 'shift')
        G.add(SHS, lambda v, m=np.array(shs0, float): v - m, [sgs, sgs], 'shift')
    else:
        G.add(SHB + SHS, lambda v: v - np.array(list(shift_r) + shs0, float), [1e-3] * 4, 'fixed')
    for var, l0, key in ((LF, lf0, 'LF'), (LB, lb0, 'LB')):
        if not flag('CALL_LOSS') or key + '_FIX' in ENV:
            G.add([var], lambda v, s=float(ENV.get(key + '_FIX', l0)): v[0] - s, 1e-3, 'fixed')
        else:
            G.add([var], lambda v, s=l0: v[0] - s, float(ENV.get(key + '_SIG', '15')), 'call_loss')
    for var, s0_, fixk in ((SL_, sl0, 'SL_FIX'), (SR_, sr0, 'SR_FIX')):
        if fixk in ENV or not flag('STRAFE'):
            G.add([var], lambda v, s=s0_: v[0] - s, 1e-4, 'fixed')
        else:
            G.add([var], lambda v, s=s0_: v[0] - s, 0.4, 'strafe')
    for w in scale_walls:
        if abl['fixed']:
            G.add([S[w]], lambda v, s=odo_fixed: v[0] - s, 1e-4, 'fixed')
            continue
        G.add([S[w]], lambda v: v[0] - 1.0, SIG_WEAK, 'weak')
        if abl['slope'] and slopes.get(w):
            th = float(np.mean(slopes[w]))
            G.add([S[w]], lambda v, s=sm['A'] + sm['B'] * th: v[0] - s, sm.get('sigma') or 0.06, 'slope')
            n_slope += 1
    if not abl['fixed'] and flag('INCAL'):
        inc = {}
        obl = {e['wall'] - 1 for e in evs if e.get('ev') == 'cal_oblique' and 'wall' in e}
        for e in evs:
            # Dec 13: only moves made with the wall walk's own call count (s depends on the call): the front
            # calibration's matched steps ('match'); lap 3's 25 mm pairs only with BE_INCAL_PAIRS=1
            if e.get('ev') == 'cal_result' and e.get('side') == 'F' and (e.get('wall') not in obl or
                                                                          ENV.get('INCAL_OBLIQUE') == '1'):
                vals = [(p['s'], p['ux'], e.get('wall') in obl) for p in e.get('match') or []]
                if not vals and ENV.get('INCAL_PAIRS') == '1':
                    vals = [(p['s'], p['ux'], False) for p in e.get('pair_cont') or []]
                if vals:
                    inc.setdefault(wmap(e['wall']), []).extend(vals)
            if e.get('ev') == 'step' and e.get('step_ev') == 'edge_cal' and e.get('s'):
                inc.setdefault(wmap(e['wall']), []).append((e['s'], e['ux'], False))
        for item in filter(None, ENV.get('INCAL_EXTRA', '').split(',')):   # debug: w:s:u injected measurements
            w_, s_, u_ = item.split(':')
            inc.setdefault(int(w_), []).append((float(s_), float(u_), False))
        # backward walk scale from the calibrations' backward moves (probe-measured, Dec 13 sim: the prior 0.75 +- 0.3
        # alone let s_back drift to 0.66 vs 0.86 true and the long back-ups at convex corners went wrong)
        bks = [p['s'] for e in evs if e.get('ev') == 'cal_result' for p in e.get('pairs') or []
               if p.get('ux', 0) < -15 and 0.2 < p['s'] < 2.0]
        if len(bks) >= 3:
            med = float(np.median(bks))
            mad = float(np.median(np.abs(np.array(bks) - med))) * 1.48
            G.add([SB], lambda v, s=med: v[0] - s, max(0.03, mad / math.sqrt(len(bks)) * 2), 'incal_back')
        SBAR = G.var(1, 1e-6)[0]
        x0 = np.append(x0, float(np.mean([v[0] for vs in inc.values() for v in vs])) if inc else 1.15) \
            if len(x0) < G.n else x0
        for w in scale_walls:
            G.add([S[w], SBAR], lambda v: v[0] - v[1], SIG_S_MEAN, 'incal_mean')
        for w, vs in inc.items():
            if w not in S or not vs:
                continue
            ss = [v[0] for v in vs]
            sd = float(np.std(ss)) if len(ss) > 1 else SIG_INCAL_ONE
            sig = max(SIG_INCAL_MIN, max(sd, SIG_INCAL_ONE / 2) / math.sqrt(len(ss)))
            if any(v[2] for v in vs):            # on an oblique end wall (35-70 deg): sideways slip biases it
                sig = max(sig, SIG_INCAL_OBLIQUE)
            if flag('CALL_LOSS'):
                # a measured move: real = s_w u - L, so the measured s = s_w - L / u
                iu = float(np.mean([1.0 / v[1] for v in vs]))
                G.add([S[w], LF], lambda v, s=float(np.mean(ss)), iu=iu: v[0] - v[1] * iu - s, sig, 'incal')
            else:
                G.add([S[w]], lambda v, s=float(np.mean(ss)): v[0] - s, sig, 'incal')
            n_cal += 1
    if abl['cal'] and not abl['fixed'] and flag('CAL_S'):
        oblique = {e['wall'] - 1 for e in evs if e.get('ev') == 'cal_oblique' and 'wall' in e}
        for e in evs:
            if e.get('ev') == 'cal_result' and e.get('side') == 'F' and e.get('wall') in oblique:
                continue                          # front calibration on an end wall far off square (Dec 13)
            if e.get('ev') == 'cal_result' and e.get('ok') and e.get('s_fwd') is not None:
                w = wmap(e['wall'])
                if w not in S:
                    continue
                sig = max(e['sem'], SIG_CAL_MIN) if e.get('sem') else SIG_CAL_ONE
                s_cal = e['s_fwd']
                if e.get('side') == 'R' and e['wall'] in r3_walls and r3a and r3a_run:
                    s_cal *= r3a_run / r3a          # s was measured with the run's R3 line: rescale to r3a
                    sig *= r3a_run / r3a
                G.add([S[w]], lambda v, s=s_cal: v[0] - s, sig, 'cal')
                n_cal += 1
    info = dict(stops=len(stops), contacts=len(contacts), walls=walls, scale_walls=scale_walls,
                n_vars=G.n, n_factors=len(G.factors), n_slope=n_slope, n_cal=n_cal, closed_at=m)
    raw_walls = sorted({e['wall'] for e in probes if 'wall' in e})
    info['motion_calls_used'] = sim_calls_used
    info['reassigned_contact_frames'] = reassigned
    return G, x0, dict(LF=LF, P=P, WL=WL, S=S, SB=SB, SL=SL_, SR=SR_, walls=walls, m=m, wmap=wmap, stops=stops, raw_walls=raw_walls,
                       segs=segs, shift_r=shift_r, SHB=SHB, SHS=SHS), info


# ---------------------------------------------------------------- map from the solution
def wall_line(x, WL, w):
    al, d = x[WL[w][0]], x[WL[w][1]]
    yaw = math.degrees(al) - 90.0                 # heading of the robot along the wall
    off = d                                       # n . q = d, n = left normal of yaw = (cos al, sin al)
    return yaw, off


def lap(x, V):
    """Polygon of walls 1..m-1 in x9_close.lap_polygon conventions: (L, a, theta1, c0), or None.
    Closed lap (m corners): raw walls 0..m; with closure wall m-1 = wall 0 and wall m = wall 1.
    Not closed: every wall 0..last, the lengths of walls 1..last-1."""
    WL, wm, m = V['WL'], V['wmap'], V['m']
    last = m if m is not None else max(V['raw_walls'])
    seq = [wm(k) for k in range(last + 1)]
    if any(w not in WL for w in seq):
        return None
    lines = [wall_line(x, WL, w) for w in seq]
    cs = [x9_close.intersect(lines[k], lines[k + 1]) for k in range(len(lines) - 1)]
    if len(cs) < 2 or any(c is None for c in cs):
        return None
    L = [math.dist(cs[i - 1], cs[i]) for i in range(1, len(cs))]
    a = [x9_close.wrap(lines[i + 1][0] - lines[i][0]) for i in range(1, len(lines) - 1)]
    return L, a, lines[1][0], cs[0]


def report_one(name, G, x0, V, info, truth, verbose):
    x, cost = G.solve(x0, verbose=verbose)
    if ENV.get('SHDBG'):
        print(f"  [{name}] shift single {x[V['SHB']].round(1)} stepped {x[V['SHS']].round(1)} sback {x[V['SB']]:.3f}")
    res = dict(ablation=name, cost=round(cost, 1), n_factors=info['n_factors'], n_cal=info['n_cal'],
               n_slope=info['n_slope'], scales={str(w): round(float(x[i]), 4) for w, i in V['S'].items()}, call_gain_mm=round(-float(x[V['LF']]), 2))
    lp = lap(x, V)
    if lp is None:
        res['error'] = 'no closed polygon of walls'
        return res, x
    L, a, th1, c0 = lp
    res.update(L=[round(v, 1) for v in L], turns=[round(v, 2) for v in a])
    # 1-sigma of each length from the covariance (numeric gradient of L(x))
    try:
        C = G.covariance()
        grad = np.zeros((len(L), G.n))
        for j in sorted({i for w in V['WL'].values() for i in w}):   # L depends on the wall lines only
            xp = x.copy()
            xp[j] += G.eps[j]
            lp2 = lap(xp, V)
            if lp2:
                grad[:, j] = (np.array(lp2[0]) - np.array(L)) / G.eps[j]
        CL = grad @ C @ grad.T                   # full covariance of the lengths (Dec 18: NEES with it)
        sig = [math.sqrt(max(0.0, v)) for v in np.diag(CL)]
        res['L_sigma'] = [round(v, 1) for v in sig]
        res['L_cov'] = [[round(float(v), 1) for v in row] for row in CL]
    except Exception as e:
        res['L_sigma_error'] = str(e)
    if truth:
        tL, ta, names = x9_close.truth_polygon(truth)
        n = min(len(L), len(tL))
        c = x9_close.compare(L[:n], a[:n], tL[:n], ta[:n])
        res['names'] = names[:n]
        res['len_err_pct'] = [round(v, 1) for v in c['len_err_pct']]
        res['len_rms_pct'] = round(c['len_rms_pct'], 2)
        res['turn_rms'] = round(c['turn_rms'], 2)
        if V['m'] is not None and n == len(tL):
            ce = x9_close.corner_errors(x9_close.polygon_points(c0, th1, L, a)[:-1],
                                        x9_close.polygon_points((0, 0), 0, tL, ta)[:-1])
            res['corner_rms_cm'] = round(math.sqrt(sum(e * e for e in ce) / len(ce)) / 10, 2)
        if res.get('L_sigma'):
            z = [(L[i] - tL[i]) / max(res['L_sigma'][i], 1e-6) for i in range(n)]
            res['nees'] = round(sum(v * v for v in z) / n, 2)
    if truth:
        res['metrics'] = scoring.score(L, a, truth, V['m'] is not None, res.get('L_cov'))
    res['_poly'] = (c0, th1, L, a)
    return res, x


def frontend_result(fmap, truth):
    """The front end's own map (x9 dead reckoning + probes, and x9_close's closure correction)."""
    walls = [w for w in (fmap.get('walls') or []) if w.get('yaw') is not None and w.get('pts')]
    if len(walls) < 4:
        return []
    out = []
    try:
        L, t, th1, c0 = x9_close.lap_polygon(walls)
    except TypeError:                            # two consecutive wall lines parallel: no corner between them
        return []
    variants = [('frontend_raw', L, t)]
    if fmap.get('closed'):
        r = x9_close.close_loop(L, t, th1)
        variants.append(('frontend_closure', r['L'], r['a']))
        # Dec 15 (Sean): wall directions corrected by the gyro drift that the 360 deg closure reveals
        wg, rate = x9_close.drift_correct(walls, fmap.get('corners'))
        if rate is not None:
            _, tg, thg, _ = x9_close.lap_polygon(wg)
            # lengths stay the raw ones (walked along each wall); only the turns come from the corrected gyro
            variants.append(('frontend_gyro360_raw', L, tg))
            rg = x9_close.close_loop(L, tg, thg)
            variants.append(('frontend_gyro360', rg['L'], rg['a']))
    for name, LL, aa in variants:
        res = dict(ablation=name, L=[round(v, 1) for v in LL], turns=[round(v, 2) for v in aa])
        if truth:
            tL, ta, names = x9_close.truth_polygon(truth)
            n = min(len(LL), len(tL))
            c = x9_close.compare(LL[:n], aa[:n], tL[:n], ta[:n])
            res.update(names=names[:n], len_err_pct=[round(v, 1) for v in c['len_err_pct']],
                       len_rms_pct=round(c['len_rms_pct'], 2), turn_rms=round(c['turn_rms'], 2))
            if fmap.get('closed') and n == len(tL):
                ce = x9_close.corner_errors(x9_close.polygon_points(c0, th1, LL, aa)[:-1],
                                            x9_close.polygon_points((0, 0), 0, tL, ta)[:-1])
                res['corner_rms_cm'] = round(math.sqrt(sum(e * e for e in ce) / len(ce)) / 10, 2)
            res['metrics'] = scoring.score(LL, aa, truth, bool(fmap.get('closed')))
        res['_poly'] = (c0, th1, LL, aa)
        out.append(res)
    return out


def plot(path, results, truth):
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        return None

    def framed(P):
        (x0, y0), (x1, y1) = P[0], P[1]
        ang = math.atan2(y1 - y0, x1 - x0)
        c, s = math.cos(-ang), math.sin(-ang)
        return [(((x - x0) * c - (y - y0) * s) / 10, ((x - x0) * s + (y - y0) * c) / 10) for x, y in P]
    fig, ax = plt.subplots(figsize=(7, 7), dpi=150)
    if truth:
        tL, ta, _ = x9_close.truth_polygon(truth)
        ax.plot(*zip(*framed(x9_close.polygon_points((0, 0), 0, tL, ta))), color='#222', lw=3, label='tape')
    colors = ['#257de0', '#f47230', '#2a9d55', '#9b51e0', '#d6336c', '#888', '#c9a227', '#17a2b8']
    for r, col in zip(results, colors):
        if '_poly' not in r:
            continue
        c0, th1, L, a = r['_poly']
        lab = r['ablation'] + (f" ({r['len_rms_pct']:.1f}%)" if 'len_rms_pct' in r else '')
        ax.plot(*zip(*framed(x9_close.polygon_points(c0, th1, L, a))), color=col, lw=1.4,
                ls='-' if r['ablation'] == 'full' else '--', label=lab)
    ax.set_aspect('equal')
    ax.grid(alpha=.25)
    ax.set_xlabel('cm (x = along the first wall after corner 0)')
    ax.legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(path)
    return path


def report(folder, truth=None, only=None, verbose=False, start_wall=None):
    cfg, evs, F, fmap = load_run(folder)
    if truth is None:
        truth = (cfg.get('args') or {}).get('truth')
    if only is None and cfg.get('probe_model') == 'toe':
        only = ['sim_model']
    tr = json.load(open(truth)) if truth and os.path.exists(truth) else None
    if tr and start_wall:                        # a run that started on another wall than the truth's first
        tr = scoring.rotate_truth(tr, start_wall)
    results = frontend_result(fmap, tr)
    for name, abl in ABLATIONS.items():
        if only is not None and name not in only:
            continue
        if abl.get('SIMODO') and (cfg.get('args') or {}).get('gait') == 'wave':
            print(f'{name}: no motion table for wave gait, skipping')
            continue
        G, x0, V, info = build(cfg, evs, F, fmap, abl)
        if abl.get('SIMODO'):
            print(f"{name}: {info['motion_calls_used']} complete translation calls used")
        if name == 'full' or (only and len(only) == 1):
            print(f"back end: {info['stops']} poses, {info['contacts']} contacts, walls {info['walls']}, "
                  f"{info['n_vars']} variables, {info['n_factors']} factors, slope priors {info['n_slope']}, "
                  f"corner calibrations {info['n_cal']}, loop closed at corner {info['closed_at']}")
        r, x = report_one(name, G, x0, V, info, tr, verbose)
        if abl.get('SIMODO'):
            r['motion_calls_used'] = info['motion_calls_used']
        results.append(r)
    # table
    print(f"\n{'map':>17} {'len rms %':>9} {'turn rms':>8} {'corner cm':>9} {'NEES':>6}  wall length errors %")
    for r in results:
        f = lambda k, fmt: (format(r[k], fmt) if r.get(k) is not None else '-')
        errs = ' '.join(f'{v:+5.1f}' for v in r.get('len_err_pct', []))
        print(f"{r['ablation']:>17} {f('len_rms_pct', '9.1f'):>9} {f('turn_rms', '8.1f'):>8} "
              f"{f('corner_rms_cm', '9.1f'):>9} {f('nees', '6.2f'):>6}  {errs}"
              + (f"  ({r['error']})" if r.get('error') else ''))
    full = next((r for r in results if r['ablation'] == 'full'), None)
    if full and full.get('L'):
        print('\nfull back end, wall lengths (cm) +- 1 sigma' + (', tape' if tr else '') + ':')
        names = full.get('names') or [str(i + 1) for i in range(len(full['L']))]
        tL = x9_close.truth_polygon(tr)[0] if tr else None
        for i, L in enumerate(full['L']):
            sg = full.get('L_sigma', [None] * len(full['L']))[i]
            print(f"  {names[i] if i < len(names) else i + 1:>4}: {L / 10:6.1f}" + (f" +- {sg / 10:4.1f}" if sg else '')
                  + (f"   tape {tL[i] / 10:5.1f}" if tL and i < len(tL) else ''))
        print('  scales s_w: ' + ', '.join(f'{w}:{s:.3f}' for w, s in full['scales'].items()))
    if tr:
        # Dec 18 (paper Table I): the separate metrics, no composite score
        print(f"\n{'map':>22} {'corners':>8} {'corner cm':>9} {'scale %':>7} {'len mm':>6} {'scaled':>6} "
              f"{'len %':>5} {'turn':>5} {'NEES':>6} {'band95':>11} {'<2sig':>5}")
        for r in results:
            m = r.get('metrics') or {}
            g = lambda k, fmt='': format(m[k], fmt) if m.get(k) is not None else '-'
            print(f"{r['ablation']:>22} {str(m.get('corners_reached', '-')) + '/' + str(m.get('corners_true', '-')):>8} "
                  f"{g('corner_rmse_cm'):>9} {g('scale_pct'):>7} {g('len_rms_mm', '.0f'):>6} "
                  f"{g('len_rms_mm_scaled', '.0f'):>6} {g('len_rms_pct'):>5} {g('turn_rmse_deg'):>5} "
                  f"{g('nees'):>6} {str(m.get('nees_band95', '-')):>11} {g('within_2sigma'):>5}")
    png = plot(os.path.join(folder, 'backend_maps.png'), results, tr)
    out = [{k: v for k, v in r.items() if k != '_poly'} for r in results]
    with open(os.path.join(folder, 'backend.json'), 'w') as fh:
        json.dump(out, fh, indent=1)
    print(f'\nback end results -> {folder}/backend.json' + (f', {png}' if png else ''))
    return out


def main():
    ap = argparse.ArgumentParser(description='offline factor-graph back end on an exp3 / exp4 run folder')
    ap.add_argument('folder')
    ap.add_argument('--truth', help='course tape JSON (default: run config, empty to disable)')
    ablations = ap.add_mutually_exclusive_group()
    ablations.add_argument('--only', nargs='+', choices=list(ABLATIONS), help='only these ablations')
    ablations.add_argument('--all', action='store_true', help='run all ablations')
    ap.add_argument('-v', action='store_true', help='print the solver iterations')
    ap.add_argument('--start-wall', help="the truth wall the run started on, e.g. B (default: the truth's first)")
    a = ap.parse_args()
    report(a.folder.rstrip('/'), a.truth, list(ABLATIONS) if a.all else a.only, a.v, a.start_wall)


if __name__ == '__main__':
    main()
