"""Dec 13 experiment 5: does the first step after a direction change lose distance?

The corner calibrations (step back, step forward, ...) measure a forward walk scale s ~ 0.95, while
the walls need s ~ 1.15-1.3, although both walk one ~50 mm step at a time with a stop in between.
The one difference left: every calibration step REVERSES the direction, a wall walk does not.
This test measures both kinds of step against the same reference, with no ruler: the END of a
wall (a free-standing box corner), found by the L2 sweep (probe side S, reach 130 mm behind L2).

    s = (sweep reading after - before) / forward odometry of the step   (real / commanded)

Step kinds:  cont = forward after a forward step     rev = forward after a backward step
             back = any backward step (s_back)

Run from code/, robot on the floor next to a box at least ~40 cm long, wall on the robot's LEFT,
L2 about 5-10 cm before the box's end (the end is ahead):
    python3 exp5_edge_scale.py                       # 4 cycles at the default slip compensation
    python3 exp5_edge_scale.py --cycles 3 --phis 12 20   # also at a larger crab angle
Raw data -> logs/exp5_edge_scale_<stamp>/ (frames csv, events.jsonl, steps.csv, summary.json).
"""
import argparse
import math
import statistics

import utils.robot as robot
from utils.corner_cal import body_u
from utils.esp_link import add_link_args, open_link
from utils.robot import Robot, clip
from utils.runlog import RunLog, module_constants

WIN_LO, WIN_HI = -10.0, 100.0   # sweep readings (past, mm) trusted inside this window
P1 = 20.0                       # where each cycle starts: the end ~20 mm behind L2
REACH_PAST = 25.0               # sweep reach = gap + this (as x8 find_end)


class Test:
    def __init__(self, bot, run, a):
        self.bot, self.run, self.a = bot, run, a
        self.h = None
        self.gap = 25.0
        self.p = None               # last sweep reading (None = not measured at the current spot)
        self.last_dir = 0           # +1 forward, -1 backward: the direction of the previous step
        self.rows = []
        self.repeat = []

    def odo(self):
        f = self.bot._frame()
        return f['odo_x'], f['odo_y'], f['odo_yaw']

    def sweep(self):
        reach = clip(self.gap + REACH_PAST, 30.0, 70.0)
        sw = self.bot.sweep(reach)
        self.run.ev('x5_sweep', state=sw['state'], reach=round(reach, 1),
                    past=round(sw['past'], 1) if sw['past'] is not None else None)
        return sw

    def measure(self):
        """past (mm) if the end is behind L2 inside the window, else None."""
        sw = self.sweep()
        if sw['state'] == 'end' and WIN_LO <= sw['past'] <= WIN_HI:
            return sw['past']
        return None

    def side_gap(self):
        """P (60 mm behind L2) still has the wall when the end is < ~50 mm behind: refresh the gap."""
        r = self.bot.probe('P')
        if r['contact'] and r['gap'] is not None and -5 < r['gap'] < 80:
            self.gap = r['gap']
            self.run.ev('x5_gap', gap=round(r['gap'], 1))

    def step(self, d, phi, cycle, measure=True):
        """One wall-following-sized walk (d = +-step) and the sweep after it."""
        kind = 'back' if d < 0 else ('cont' if self.last_dir > 0 else 'rev')
        p0 = self.p
        o0 = self.odo()
        self.bot.drift_deg = phi
        est = self.bot.walk(d, heading=self.h)
        o1 = self.odo()
        ux, uy = body_u(o0, o1)
        self.last_dir = 1 if d > 0 else -1
        self.p = self.measure() if measure else None
        s = None
        if p0 is not None and self.p is not None and abs(ux) > 15:
            s = (self.p - p0) / ux
        row = dict(cycle=cycle, phi=phi, kind=kind, cmd=d, u_x=round(ux, 1), u_y=round(uy, 1),
                   est=round(est, 1), p0=p0, p1=self.p, s=round(s, 4) if s is not None else None,
                   yaw_err=round(self.bot.yaw() - self.h, 2))
        self.rows.append(row)
        self.run.ev('x5_step', **row)
        print(f'  {kind:4s} {d:+5.0f}  odo {ux:+6.1f}  past {p0} -> {self.p}   s {row["s"]}')
        return s

    def find_end(self):
        """Walk forward like the follower until L misses, then sweep; settle near P1."""
        r = self.bot.probe('L')
        if not r['contact']:
            raise RuntimeError('L2 does not touch the box: put the wall on the left, 1-4 cm away')
        self.gap = r['gap']
        for _ in range(8):
            self.bot.walk(self.a.step, heading=self.h)
            self.last_dir = 1
            r = self.bot.probe('L')
            if not r['contact']:
                break
            self.gap = r['gap']
        else:
            raise RuntimeError('the wall did not end within 8 steps')
        for _ in range(4):
            sw = self.sweep()
            if sw['state'] == 'end' and sw['past'] <= WIN_HI:
                self.p = sw['past']
                if self.p > P1 + 35:            # too far past: one step back
                    self.bot.walk(-self.a.step, heading=self.h)
                    self.last_dir = -1
                    continue
                return
            if sw['state'] == 'wall':         # the end is still ahead
                self.bot.walk(self.a.step, heading=self.h)
                self.last_dir = 1
            else:                             # none: the end is > ~110 mm behind
                self.bot.walk(-self.a.step, heading=self.h)
                self.last_dir = -1
        raise RuntimeError('could not settle next to the wall end')

    def cycle(self, k, phi):
        """From ~P1:  F  B  F  B  B  F  F  B  -> rev, back, rev, back, (back, unmeasured), (fwd, start
        unmeasured), cont, back. Plus one repeat sweep at the start (repeatability)."""
        st = self.a.step
        if self.p is None:
            self.p = self.measure()
        for _ in range(2):                        # the back steps are shorter: the spot creeps forward
            if self.p is not None and self.p > P1 + 30:
                self.step(-st, phi, k)
        q = self.measure()
        if self.p is not None and q is not None:
            self.repeat.append(q - self.p)
            self.p = q
        self.side_gap()
        self.step(+st, phi, k)
        self.step(-st, phi, k)
        self.side_gap()
        self.step(+st, phi, k)
        self.step(-st, phi, k)
        self.step(-st, phi, k, measure=False)     # end ~45 mm AHEAD of L2: nothing to sweep
        self.step(+st, phi, k)
        self.step(+st, phi, k)                    # the continuous step
        self.step(-st, phi, k)


def summarize(rows, repeat):
    out = {}
    for phi in sorted({r['phi'] for r in rows}):
        for kind in ('cont', 'rev', 'back'):
            v = [r['s'] for r in rows if r['phi'] == phi and r['kind'] == kind and r['s'] is not None]
            if v:
                out[f'{kind}_phi{phi:g}'] = dict(n=len(v), mean=round(statistics.mean(v), 4),
                                                 sd=round(statistics.stdev(v), 4) if len(v) > 1 else None)
    if len(repeat) > 1:
        out['sweep_repeat_sd_mm'] = round(statistics.stdev(repeat), 2)
        out['sweep_repeat_mean_mm'] = round(statistics.mean(repeat), 2)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--cycles', type=int, default=5, help='cycles per crab angle')
    ap.add_argument('--phis', type=float, nargs='*', default=[robot.DRIFT_DEG],
                    help='slip compensation angles to test, deg (walk steers left by this)')
    ap.add_argument('--step', type=float, default=50.0, help='mm per walk (as along a wall)')
    add_link_args(ap)
    a = ap.parse_args()

    link = open_link(a)
    run = RunLog('exp5_edge_scale', link, a)
    bot = Robot(link, folder=run.dir)
    run.attach(bot)
    run.add_config(frames=bot.log_path, robot=module_constants(robot),
                   x5=dict(WIN_LO=WIN_LO, WIN_HI=WIN_HI, P1=P1, REACH_PAST=REACH_PAST))
    print(f'run folder -> {run.dir}')
    t = Test(bot, run, a)
    try:
        bot.ready()
        input('\nbox on the LEFT, L2 5-10 cm before its end, 1-4 cm from it. Enter (Ctrl+C = stop): ')
        t.h = bot.yaw()
        t.find_end()
        print(f'end found: {t.p:.1f} mm behind L2')
        for phi in a.phis:
            for k in range(a.cycles):
                print(f'\ncycle {k + 1}/{a.cycles}, slip compensation {phi:g} deg')
                if t.p is None:
                    t.find_end()
                t.cycle(k, phi)
    except (TimeoutError, RuntimeError) as e:
        print(f'\n{e}')
        run.ev('error', msg=str(e))
    except KeyboardInterrupt:
        print()
    finally:
        run.save_csv('steps.csv', t.rows)
        summ = summarize(t.rows, t.repeat)
        run.save_json('summary.json', summ)
        try:
            bot.close()
        except SystemExit:
            pass
    print('\nscale s = real / odometry (wall walks need ~1.15-1.3, corner calibrations gave ~0.95):')
    for k, v in summ.items():
        print(f'  {k:>22}: {v}')
    run.close()
    print(f'raw data -> {run.dir}/')


if __name__ == '__main__':
    main()
