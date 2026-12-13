"""Dec 12 experiment, part 2: test the corner scale calibration on its own.

The calibration (utils/corner_cal.py) measures a wall's walk scale s with a probe leg against the
wall ahead (front leg L1, probe F) or behind (rear leg L3, probe R, needs the Dec 12 firmware):
step away, probe, step back, probe; s = probed gap change / commanded step. Here it runs alone, so
its accuracy can be checked against a ruler before it goes into the formal lap.

Modes:
    python3 exp2_corner_cal.py corner     # (default) at a real CONCAVE corner, as in exp4: robot
                                          # parallel to the wall on its left, the wall ahead within
                                          # ~6 cm of the front toe. Front cal -> back up -> turn right
                                          # -> align on the new wall -> rear cal.
    python3 exp2_corner_cal.py front      # robot facing a wall (front toe ~1-6 cm from it): front cal only
    python3 exp2_corner_cal.py rear       # back to a wall (rear toe ~1-6 cm from it): rear cal only
Options:
    --trials 3     repeat (you re-place the robot between trials): spread of s between trials
    --n 4          round trips per calibration (default 4)
    --ruler        at EVERY stop, type the gap you measure: probing toe tip (L1 front / L3 rear,
                   standing on the floor) to the wall, mm. Gives the true s of every move and the
                   probe line ext = a * gap + b; at the end you can save a, b to calib/probe_gain.json.

What it prints per calibration: s forward (the direction the robot walks along a wall) with its
standard error, s backward, the slope-model s for the same floor, and with --ruler the true s.
Raw data -> logs/exp2_corner_cal_<date>_<time>/ (frames csv, events.jsonl, stops.csv, cals.csv).
"""
import argparse
import math
import statistics

import x8_follow as x8
from utils import calib
from utils.corner_cal import CAL_N, CAL_STEP, CornerCal, body_u
from utils.esp_link import add_link_args, open_link
from utils.robot import Robot
from utils.runlog import RunLog, ask_number, module_constants
import utils.robot as robot


def line_fit(xs, ys):
    n = len(xs)
    mx, my = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    a = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx
    b = my - a * mx
    res = [y - (a * x + b) for x, y in zip(xs, ys)]
    sd = math.sqrt(sum(e * e for e in res) / (n - 2)) if n > 2 else None
    return a, b, sd


def true_scales(stops, side):
    """With --ruler: true s of every move from the typed gaps (forward moves only)."""
    sg = 1.0 if side == 'F' else -1.0
    out = []
    for p, q in zip(stops, stops[1:]):
        if p.get('ruler') is None or q.get('ruler') is None or q.get('resume'):
            continue
        ux, _ = body_u(p['odo'], q['odo'])
        if ux > 15:
            out.append(-sg * (q['ruler'] - p['ruler']) / ux)
    return out


SIDE_GAP = 30.0          # mm: L2 toe to the wall on the left while calibrating (corner mode)
SIDE_BAND = (15.0, 45.0)  # strafe back to SIDE_GAP when outside this band


def keep_side(bot, run, label, tries=3):
    """Corner mode: keep the wall on the LEFT at SIDE_GAP (side probe L2, strafe). exp2 run 151816: after
    the turn L2 already touched the new wall (A/P gap ~ -10 mm) and rubbed along it during the rear
    calibration. Returns (gap or None, moved)."""
    moved = False
    for _ in range(tries):
        r = bot.probe('L')
        g = r['gap'] if r['contact'] else None
        run.ev('side_check', label=label, gap=g)
        if g is not None and SIDE_BAND[0] <= g <= SIDE_BAND[1]:
            break
        d = 40.0 if g is None else g - SIDE_GAP        # + = strafe LEFT (toward the wall)
        d = math.copysign(min(max(abs(d), 15.0), 40.0), d)
        print(f'    side gap {g if g is None else round(g)} mm -> strafe {d:+.0f} mm')
        bot.strafe(d)
        moved = True
    return g, moved


REAR_PROBE = 'R'


def one(cal, bot, run, side, k, rows, stops_all, heading):
    acc = bot.standing_accel(2.0)
    th = None
    if acc is not None:
        th = -math.degrees(math.asin(robot.clip((acc[0] - robot.TILT_B[0]) / robot.GRAVITY, -1, 1)))
    # the slope ALONG the wall: for the rear calibration the robot faces along the wall already,
    # for the front one too (it faces the wall ahead = it walks along the wall it is finishing)
    res = cal.run(side, probe=REAR_PROBE if side == 'R' else None)
    tr = true_scales(cal.stops, side)
    model = robot.SCALE_S0 + robot.SCALE_K * th if th is not None else None
    row = dict(trial=k, side=side, ok=res['ok'], s_fwd=res['s_fwd'], sem=res['sem'], sd_fwd=res['sd_fwd'],
               n_fwd=res['n_fwd'], s_back=res['s_back'], n_back=res['n_back'], theta_deg=th, s_model=model,
               s_true=statistics.mean(tr) if tr else None, n_true=len(tr), why=res['why'])
    rows.append(row)
    for st in cal.stops:
        stops_all.append(dict(trial=k, side=side, **{kk: v for kk, v in st.items() if kk != 'odo'},
                              odo_x=st['odo'][0], odo_y=st['odo'][1], odo_yaw=st['odo'][2]))
    f = lambda v: '  -  ' if v is None else f'{v:.3f}'
    print(f"  [{side}] s_fwd {f(row['s_fwd'])} +-{f(row['sem'])}   s_back {f(row['s_back'])}   "
          f"slope model {f(model)}" + (f"   TRUE {f(row['s_true'])}" if tr else ''))
    run.ev('trial_result', **row)
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('mode', nargs='?', choices=['corner', 'front', 'rear'], default='corner')
    ap.add_argument('--trials', type=int, default=1)
    ap.add_argument('--n', type=int, default=CAL_N, help='round trips per calibration')
    ap.add_argument('--step', type=float, default=CAL_STEP, help='mm per move away from the wall')
    ap.add_argument('--ruler', action='store_true', help='type the true toe-to-wall gap at every stop')
    ap.add_argument('--rear-probe', choices=['R', 'B'], default='R',
                    help='rear leg: R = L3 (default), B = R3 (Dec 13 firmware); with --ruler B fits rear_r3')
    ap.add_argument('--turn-room', type=float, default=x8.TOE_RADIUS + 30)
    add_link_args(ap)
    a = ap.parse_args()
    global REAR_PROBE
    REAR_PROBE = a.rear_probe

    model = calib.apply_slope_model()
    link = open_link(a)
    run = RunLog('exp2_corner_cal', link, a)
    bot = Robot(link, folder=run.dir)
    run.attach(bot)
    run.add_config(slope_model=model, probe_gain=calib.probe_gain(), frames=bot.log_path,
                   robot=module_constants(robot))
    print(f'run folder -> {run.dir}')
    ruler = (lambda label: ask_number(f'    ruler [{label}]: toe tip to wall, mm (Enter = skip): ',
                                      allow_blank=True)) if a.ruler else None
    heading = [None]
    # corner mode: the wall on the left is checked between round trips (front and rear), strafing back
    # to SIDE_GAP if the back-and-forth walking drifted toward or away from it
    between = (lambda: keep_side(bot, run, 'between')[1]) if a.mode == 'corner' else None
    cal = CornerCal(bot, lambda d: bot.walk(d, heading=heading[0]), run, n=a.n, step=a.step, ruler=ruler,
                    between=between)
    cal.match = 0       # exp2 keeps the approach + round trips (probe-line ruler test)
    rows, stops = [], []
    try:
        bot.ready()
        for k in range(1, a.trials + 1):
            cal.step = a.step
            run.ctx['trial'] = k
            if a.mode == 'front':
                input(f'\n[trial {k}] robot FACING a wall, front toe 1-6 cm from it. Enter (q = Ctrl-C): ')
            elif a.mode == 'rear':
                input(f'\n[trial {k}] robot with its BACK to a wall, rear toe 1-6 cm from it. Enter: ')
            else:
                input(f'\n[trial {k}] robot at a CONCAVE corner: wall on its LEFT (L2 ~25 mm), the wall '
                      'ahead 1-6 cm from the front toe. Enter: ')
            heading[0] = bot.yaw()
            if a.mode in ('front', 'corner'):
                res = one(cal, bot, run, 'F', k, rows, stops, heading[0])
            if a.mode == 'rear':
                one(cal, bot, run, 'R', k, rows, stops, heading[0])
            if a.mode == 'corner':
                g = res['last_gap'] if res['last_gap'] is not None else 30.0
                back = a.turn_room - (x8.L1_X + g)
                if back > 0:
                    bot.walk(-back, heading=heading[0])
                turned = bot.turn(-90)
                w = bot.wall_angle()
                if w is not None and abs(w['deg']) > 2:
                    bot.turn(w['deg'])
                run.ev('corner_turn', turned=turned, residual=w['deg'] if w else None)
                print(f'  turned {turned:+.1f} deg' + (f', A/P residual {w["deg"]:+.1f}' if w else ', A/P found no wall'))
                g, moved = keep_side(bot, run, 'after_turn')   # NEW: off the new wall before walking along it
                if moved:
                    w = bot.wall_angle()                       # square up again after the strafe
                    if w is not None and abs(w['deg']) > 2:
                        bot.turn(w['deg'])
                heading[0] = bot.yaw()
                one(cal, bot, run, 'R', k, rows, stops, heading[0])
    except (TimeoutError, RuntimeError) as e:
        print(f'\n{e}')
        run.ev('error', msg=str(e))
    except KeyboardInterrupt:
        print()
    finally:
        run.save_csv('cals.csv', rows)
        run.save_csv('stops.csv', stops)
        try:
            bot.close()
        except SystemExit:
            pass
    print(f'\n{len(rows)} calibrations')
    for side in ('F', 'R'):
        rr = [r for r in rows if r['side'] == side and r['s_fwd'] is not None]
        if not rr:
            continue
        s = [r['s_fwd'] for r in rr]
        txt = f'  {side}: s_fwd mean {statistics.mean(s):.3f}'
        if len(s) > 1:
            txt += f', spread between trials sd {statistics.stdev(s):.3f}'
        sems = [r['sem'] for r in rr if r['sem'] is not None]
        if sems:
            txt += f', mean within-trial sem {statistics.mean(sems):.3f}'
        err = [r['s_fwd'] - r['s_true'] for r in rr if r['s_true'] is not None]
        if err:
            txt += f'; vs ruler: error mean {statistics.mean(err):+.3f}'
        print(txt)
    if a.ruler:
        new = {}
        for side, key in (('F', 'front'), ('R', 'rear_r3' if REAR_PROBE == 'B' else 'rear')):
            pts = [(st['ruler'], st['ext']) for st in stops if st['side'] == side and st['contact']
                   and st.get('ruler') is not None]
            if len(pts) >= 4:
                aa, bb, sd = line_fit([p[0] for p in pts], [p[1] for p in pts])
                new[key] = dict(a=round(aa, 4), b=round(bb, 2), sd=round(sd, 2) if sd else None, n=len(pts))
                print(f'  probe line {key}: ext = {aa:.3f} * gap + {bb:.1f}  (residual sd {sd:.1f} mm, {len(pts)} stops)')
        if new:
            run.save_json('probe_gain_fit.json', new)
            if input('save the probe line(s) to calib/probe_gain.json? y/n: ').strip().lower() == 'y':
                old = calib.load('probe_gain.json') or {}
                old.update(new)
                print(f"saved -> {calib.save('probe_gain.json', dict(old, source_run=run.dir))}")
    run.close()
    print(f'raw data -> {run.dir}/')


if __name__ == '__main__':
    main()
