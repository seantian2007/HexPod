"""X8: follow an L-shaped wall (one concave + one convex corner), wall on the LEFT (stage 8).

Run from code/, robot on the floor, WiFi joined, robot parallel to the wall, L2 toe ~25 mm away:
    python3 x8_follow.py                       # 50 mm steps, stop after 3 corners or 80 steps
    python3 x8_follow.py --corners 1

Each step (the robot stands still for every probe):
  1. every --align-every steps: wall_angle (A/P) -> turn parallel; probe L -> strafe back to --gap
  2. probe F (leg L1 forward, every step: it only sees ~60 mm ahead): wall ahead  -> CONCAVE corner:
        back up until the front wall is >= --turn-room from the body centre (the toes sweep a
        260 mm circle while turning), turn -90 on the gyro, wall_angle on the new wall,
        corner = turned + residual  (~ -90 for a square corner)
  3. probe L (every --side-every steps): no wall on the left        -> CONVEX corner:
        walk --clear forward (the body passes the wall end), turn +90, strafe left in --seek
        steps until probe L touches, wall_angle, corner = turned + residual (~ +90)
  4. otherwise walk --step forward.
Prints one line per step; corners -> logs/x8_<date>_<time>.csv (one row per corner), and
every step -> logs/x8steps_<date>_<time>.csv.
"""
import argparse
import csv
import math
import os
import time

from utils.esp_link import add_link_args, open_link
from utils.robot import FAST_V, Robot, ext_for

TOE_RADIUS = 260.0      # body centre -> any toe while standing (mm): the circle the toes sweep when turning
L1_X = 225.5            # L1 toe ahead of the body centre (mm)
# front probe (L1 forward), X8a 2026-11-27: ext = 1.0 * gap + 27 (gap 0..60 mm, residual std 5 mm);
# a wall 88 mm ahead was out of reach. So a front miss only says "nothing within ~60 mm":
# never walk further than FRONT_SAFE between two front probes, or L1 walks into the wall.
FRONT_SLOPE, FRONT_OFFSET = 1.0, 27.0
FRONT_SAFE = 50.0
FRONT_MAX = 80.0        # front probe reach (ext): sees a wall up to ~53 mm ahead > one step. Saves ~1 s per miss
FRONT_V = 30.0          # mm/s all the way out (where the front wall is is never known in advance)
SIDE_MARGIN = 15.0      # side probes go fast until this far short of the ext the last gap predicts
STRAFE_GAIN = 0.7       # strafe this share of the gap error per try
STRAFE_MAX = 40.0       # mm, largest single sideways correction


def front_gap(ext):
    return (ext - FRONT_OFFSET) / FRONT_SLOPE


class Follower:
    def __init__(self, bot, a):
        self.bot, self.a = bot, a
        self.k = 0
        self.dist = 0.0            # real mm walked along the current wall
        self.steps, self.corners = [], []
        self.last_gap = None       # last side gap (mm): lets the next side probe go out fast

    def log(self, **kw):
        kw.update(step=self.k, yaw=round(self.bot.yaw(), 1), along=round(self.dist), t=time.strftime('%H:%M:%S'))
        self.steps.append(kw)
        print('  ' + '  '.join(f'{k}={v}' for k, v in kw.items() if k not in ('t',)))

    def side(self):
        """Side probe, fast until SIDE_MARGIN short of where the last gap says the wall is."""
        kw = {}
        if self.last_gap is not None:
            kw = dict(v_fast=FAST_V, slow_from=ext_for(self.last_gap) - SIDE_MARGIN)
        r = self.bot.probe('L', **kw)
        self.last_gap = r['gap'] if r['contact'] else None
        return r

    def keep_gap(self, gap):
        """Closed loop: strafe toward --gap and probe again, up to 3 times (X8 run 1: one open-loop
        strafe of 39 mm only closed ~12 mm). gap = the last measured gap. Returns the new gap or None."""
        # X8 run 2: full corrections overshot both ways (into the wall / out of reach), so move only
        # STRAFE_GAIN of the error, at most STRAFE_MAX mm, and treat a miss as "about 70 mm".
        for _ in range(4):
            if gap is None:
                gap = 70.0
            err = gap - self.a.gap
            if abs(err) <= self.a.gap_tol:
                return gap
            move = math.copysign(min(abs(err) * STRAFE_GAIN, STRAFE_MAX), err)
            self.bot.strafe(move)
            self.last_gap = gap - move      # where the wall should be now (for the fast probe)
            r = self.side()
            gap = r['gap'] if r['contact'] else None
            self.log(ev='gap', move=round(move), gap=round(gap, 1) if gap is not None else None)
        return gap

    def side_lost(self):
        """Probe L missed. Before calling it a convex corner, check it is not just drift: strafe
        toward the wall --seek mm and probe again, twice (X8 run 1: the body had drifted to a
        ~65 mm gap, a miss there was read as a wall end). True = the wall really ended."""
        for _ in range(2):
            self.bot.strafe(self.a.seek)
            r = self.side()
            if r['contact']:
                self.log(ev='side_found', gap=round(r['gap'], 1))
                self.keep_gap(r['gap'])
                return False
        self.bot.strafe(-2 * self.a.seek)          # back out to where it was before turning
        return True

    def walk_watching(self, dist):
        """Walk dist in FRONT_SAFE pieces with a front probe before each (never blind).
        Returns (walked, front_gap or None)."""
        done = 0.0
        while done < dist - 1:
            f = self.bot.probe('F', max_mm=FRONT_MAX, v_fast=FRONT_V, slow_from=FRONT_MAX)
            if f['contact']:
                return done, front_gap(f['ext'])
            done += self.bot.walk(min(FRONT_SAFE, dist - done))
        return done, None

    def align(self):
        """Turn parallel to the left wall, then strafe to --gap. Returns the residual deg or None."""
        w = self.bot.wall_angle(self.last_gap)
        if w is None:
            return None
        turned = 0.0
        if abs(w['deg']) > 2.0:
            turned = self.bot.turn(w['deg'])
        if turned == 0.0:                 # no turn: the A/P gaps already give it, skip a probe
            gap = (w['gap_a'] + w['gap_p']) / 2
        else:                             # a turn shifts the body sideways (X6/X8): measure again
            r = self.side()
            gap = r['gap'] if r['contact'] else None
        self.log(ev='align', angle=round(w['deg'], 1), turned=round(turned, 1),
                 gap=round(gap, 1) if gap is not None else None)
        self.keep_gap(gap)
        return w['deg'] - turned

    def settle_on_new_wall(self, kind, turned, yaw_before):
        """After a corner turn: wall_angle on the new wall -> corner angle."""
        w = self.bot.wall_angle(self.last_gap)
        if w is None:
            print('  no wall after the corner turn: stopping')
            return False
        extra = self.bot.turn(w['deg']) if abs(w['deg']) > 2.0 else 0.0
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
            self.bot.walk(-back)
        turned = self.bot.turn(-90)
        return self.settle_on_new_wall('concave', turned, y0)

    def convex(self):
        y0 = self.bot.yaw()
        walked, fg = self.walk_watching(self.a.clear)
        if fg is not None:                 # a wall ahead after all: it was a concave corner
            self.log(ev='front_during_clear', walked=round(walked), gap=round(fg, 1))
            return self.concave(fg)
        turned = self.bot.turn(90)
        moved = 0.0
        while moved < self.a.seek_max:
            r = self.side()
            if r['contact']:
                break
            moved += self.bot.strafe(self.a.seek)
        else:
            print('  no wall found after the convex turn: stopping')
            return False
        self.log(ev='seek', moved=round(moved))
        return self.settle_on_new_wall('convex', turned, y0)

    def run(self):
        while self.k < self.a.max_steps and len(self.corners) < self.a.corners:
            self.k += 1
            if (self.k - 1) % self.a.align_every == 0:
                if self.align() is None:
                    print('  A/P probe missed: lost the wall, stopping')
                    return
            f = self.bot.probe('F', max_mm=FRONT_MAX, v_fast=FRONT_V, slow_from=FRONT_MAX)
            if f['contact']:
                g = front_gap(f['ext'])
                self.log(ev='front', ext=f['ext'], gap=round(g, 1))
                if not self.concave(g):
                    return
                continue
            gap = None
            if self.k % self.a.side_every == 0:
                s = self.side()
                if not s['contact']:
                    self.log(ev='side_miss')
                    if self.side_lost():
                        if not self.convex():
                            return
                        continue
                else:
                    gap = round(s['gap'], 1)
                    if gap > self.a.gap + 2 * self.a.gap_tol:      # drifting out: pull back in now
                        self.keep_gap(gap)
            walked = self.bot.walk(self.a.step)
            self.dist += walked
            self.log(ev='walk', gap=gap, walked=round(walked))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--step', type=float, default=FRONT_SAFE, help=f'mm walked between front probes (<= {FRONT_SAFE:.0f})')
    ap.add_argument('--side-every', type=int, default=2, help='side probe every N steps (2 x 50 mm = a 10 cm grid)')
    ap.add_argument('--gap', type=float, default=25, help='wall gap to keep (mm, L2 toe to wall)')
    ap.add_argument('--align-every', type=int, default=3, help='A/P alignment every N steps')
    ap.add_argument('--gap-tol', type=float, default=10, help='strafe back when the gap is off by more than this (mm)')
    ap.add_argument('--turn-room', type=float, default=TOE_RADIUS + 30, help='mm from body centre to the front wall before a concave turn')
    ap.add_argument('--clear', type=float, default=300, help='mm walked past the wall end before a convex turn')
    ap.add_argument('--seek', type=float, default=40, help='mm per sideways step when looking for the wall after a convex turn')
    ap.add_argument('--seek-max', type=float, default=250, help='give up after this much sideways seeking (mm)')
    ap.add_argument('--corners', type=int, default=3, help='stop after this many corners')
    ap.add_argument('--max-steps', type=int, default=80)
    add_link_args(ap)
    a = ap.parse_args()
    if a.step > FRONT_SAFE:
        ap.error(f'--step {a.step:.0f} > {FRONT_SAFE:.0f}: the front probe only sees ~60 mm ahead')

    bot = Robot(open_link(a))
    print(f'frames -> {bot.log_path}')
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
