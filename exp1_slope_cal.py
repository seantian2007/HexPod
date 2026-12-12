"""Dec 12 experiment, part 1: calibrate the slope model of the walk scale,  s = A + B * theta.

s     = real distance / commanded distance of a forward walk (the "odometry scale")
theta = floor slope along the walking direction, deg, + = downhill ahead, measured by the IMU while
        the robot stands still before the walk (utils/robot.py floor_slope(), offset TILT_B)

Each trial is a ROUND TRIP over one floor strip: stand (theta), walk --n x --step mm forward holding
the heading, you measure the real distance with a ruler; turn 180 deg, stand (theta of the other
direction, about -theta), walk back, measure again. One strip gives two points on opposite sides of
the line, so A and B separate even on a nearly flat floor. Use strips with different slopes (the
X8 wall-B strip ~0.8 deg, the open floor, the course walls) and repeat each 2-3 times.

Run from code/, robot on the floor, WiFi joined, ~0.6 m clear in front:
    python3 exp1_slope_cal.py                    # trials until you type q, 8 x 50 mm per leg
    python3 exp1_slope_cal.py --tilt             # first measure the IMU offset TILT_B (turns in place 4 x 90)
    python3 exp1_slope_cal.py --n 10 --step 50
    python3 exp1_slope_cal.py --add logs/exp1_slope_cal_<stamp>/trials.csv   # fit together with an earlier run

How to measure: tape a mark on the floor under a fixed point of the body (e.g. the front edge of
the battery plate), lay a tape measure along the walking direction, and after the walk type the
distance that point moved along it.

Raw data -> logs/exp1_slope_cal_<date>_<time>/ (frames csv, events.jsonl, trials.csv, fit.json).
At the end: least-squares fit of A, B (and the scatter sigma) over all trials; answer y to save it
to calib/slope_model.json, which exp2-exp4 and the back end then use.
"""
import argparse
import csv
import math
import statistics
import time

import utils.robot as robot
from utils import calib
from utils.corner_cal import body_u
from utils.esp_link import add_link_args, open_link
from utils.robot import GRAVITY, Robot, clip
from utils.runlog import RunLog, ask_number, module_constants


def slope_deg(ax):
    return -math.degrees(math.asin(clip((ax - robot.TILT_B[0]) / GRAVITY, -1.0, 1.0)))


def measure_tilt(bot, run, wait=3.0):
    """Stand at 4 headings 90 deg apart: a floor slope averages out, the IMU's own tilt does not."""
    input('\n[tilt] robot on a flat open spot with room to turn in place. Enter (q = quit): ')
    pts = []
    for k in range(4):
        acc = bot.standing_accel(wait)
        if acc is None:
            raise RuntimeError('no standing frames (recording on? Dec firmware?)')
        pts.append(acc[:2])
        run.ev('tilt_heading', k=k, yaw=round(bot.yaw(), 2), ax=acc[0], ay=acc[1], n=acc[2])
        print(f'  heading {k * 90:3d}: ax {acc[0]:+.3f}  ay {acc[1]:+.3f} m/s^2')
        if k < 3:
            bot.turn(90, comp=False)
    b = (statistics.mean(p[0] for p in pts), statistics.mean(p[1] for p in pts))
    print(f'  TILT_B = ({b[0]:.3f}, {b[1]:.3f})  (was {robot.TILT_B}): used for this run')
    robot.TILT_B = b
    run.ev('tilt_b', tilt_b=list(b))
    return b


def leg(bot, run, a, k, direction, strip):
    """Stand, walk n x step forward on the gyro heading, ask the ruler. Returns one trial row."""
    heading = bot.yaw()
    acc = bot.standing_accel(a.stand)
    if acc is None:
        raise RuntimeError('no standing frames (recording on? Dec firmware?)')
    th = slope_deg(acc[0])
    f0 = bot._frame()
    o0 = (f0['odo_x'], f0['odo_y'], f0['odo_yaw'])
    run.ev('leg_start', trial=k, dir=direction, strip=strip, theta=th, ax=acc[0], ay=acc[1], odo=list(o0))
    print(f'  floor {th:+.2f} deg downhill ahead (model now {robot.SCALE_S0 + robot.SCALE_K * th:.3f})')
    t0 = time.time()
    for i in range(a.n):
        bot.walk(a.step, heading=heading)
        print(f'  step {i + 1}/{a.n}', end='\r')
    print()
    f1 = bot._frame()
    o1 = (f1['odo_x'], f1['odo_y'], f1['odo_yaw'])
    ux, uy = body_u(o0, o1)
    real = ask_number('  REAL distance the body mark moved forward (mm, q = quit): ')
    side = ask_number('  sideways offset of the mark, mm (left +, Enter = skip): ', allow_blank=True)
    row = dict(trial=k, dir=direction, strip=strip, theta_deg=round(th, 3), ax=round(acc[0], 4),
               ay=round(acc[1], 4), n=a.n, step=a.step, u_x=round(ux, 1), u_y=round(uy, 1),
               real_mm=real, side_mm=side, s=round(real / ux, 4) if ux > 1 else None,
               yaw_err=round(bot.yaw() - heading, 2), t_s=round(time.time() - t0, 1),
               frame0=int(f0.get('frame', -1)), frame1=int(f1.get('frame', -1)))
    run.ev('leg_result', **row)
    print(f'  -> s = {real:.0f} / {ux:.0f} = {row["s"]:.3f}')
    return row


def fit(rows):
    """Least squares s = A + B theta. dict(A, B, sigma, n, se_A, se_B)."""
    pts = [(r['theta_deg'], r['s']) for r in rows if r.get('s') is not None]
    n = len(pts)
    if n < 3:
        return None
    mx = sum(p[0] for p in pts) / n
    my = sum(p[1] for p in pts) / n
    sxx = sum((p[0] - mx) ** 2 for p in pts)
    if sxx < 1e-6:
        return None
    B = sum((p[0] - mx) * (p[1] - my) for p in pts) / sxx
    A = my - B * mx
    res = [p[1] - (A + B * p[0]) for p in pts]
    sigma = math.sqrt(sum(e * e for e in res) / (n - 2)) if n > 2 else None
    return dict(A=A, B=B, sigma=sigma, n=n, theta_range=[min(p[0] for p in pts), max(p[0] for p in pts)],
                se_B=sigma / math.sqrt(sxx) if sigma else None,
                se_A=sigma * math.sqrt(1 / n + mx * mx / sxx) if sigma else None)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--n', type=int, default=8, help='steps per leg')
    ap.add_argument('--step', type=float, default=50.0, help='mm per step (as along a wall)')
    ap.add_argument('--stand', type=float, default=2.0, help='s standing still for the slope')
    ap.add_argument('--tilt', action='store_true', help='measure TILT_B first (4 headings)')
    ap.add_argument('--oneway', action='store_true', help='no turn-around: one leg per trial')
    ap.add_argument('--add', nargs='*', default=[], help='trials.csv of earlier exp1 runs to fit together')
    add_link_args(ap)
    a = ap.parse_args()

    model = calib.apply_slope_model()
    link = open_link(a)
    run = RunLog('exp1_slope_cal', link, a)
    bot = Robot(link, folder=run.dir)
    run.attach(bot)
    run.add_config(slope_model_before=model, frames=bot.log_path, robot=module_constants(robot))
    print(f'run folder -> {run.dir}')
    rows, tilt_b = [], None
    try:
        bot.ready()
        if a.tilt:
            tilt_b = measure_tilt(bot, run)
        k = 0
        while True:
            k += 1
            strip = input(f'\n[trial {k}] put the robot at the start of a strip, mark the body point.\n'
                          '  strip name (e.g. B, open, D; q = finish): ').strip()
            if strip.lower() == 'q':
                break
            rows.append(leg(bot, run, a, k, 'out', strip))
            if not a.oneway:
                print('  turning 180 deg in place')
                bot.turn(180, comp=False)
                input('  mark the body point again where it is now, Enter (q = quit): ')
                rows.append(leg(bot, run, a, k, 'back', strip))
    except (TimeoutError, RuntimeError) as e:
        print(f'\n{e}')
        run.ev('error', msg=str(e))
    except KeyboardInterrupt:
        print()
    finally:
        run.save_csv('trials.csv', rows)
        try:
            bot.close()
        except SystemExit:
            pass
    allrows = list(rows)
    for p in a.add:
        with open(p) as fh:
            for r in csv.DictReader(fh):
                if r.get('s'):
                    allrows.append(dict(theta_deg=float(r['theta_deg']), s=float(r['s'])))
    print(f'\n{len(rows)} legs this run, {len(allrows)} in the fit')
    for r in rows:
        print(f"  trial {r['trial']} {r['dir']:4s} strip {r['strip']:6s} theta {r['theta_deg']:+.2f}  s {r['s']}")
    f = fit(allrows)
    if f is None:
        print('not enough legs (or no spread in slope) for a fit')
        run.close()
        return
    print(f"\nfit: s = {f['A']:.3f} + {f['B']:.3f} * theta   (sigma {f['sigma']:.3f}, n {f['n']}, "
          f"theta {f['theta_range'][0]:+.2f}..{f['theta_range'][1]:+.2f} deg)")
    if f['se_A']:
        print(f"     standard errors: A +-{f['se_A']:.3f}, B +-{f['se_B']:.3f}")
    print(f"     before: s = {model['A']:.3f} + {model['B']:.3f} * theta ({model['source']})")
    run.save_json('fit.json', dict(f, tilt_b=tilt_b or list(robot.TILT_B), files_added=a.add))
    ans = input('save this fit to calib/slope_model.json (used by exp2-exp4 and the back end)? y/n: ')
    if ans.strip().lower() == 'y':
        path = calib.save('slope_model.json', dict(f, tilt_b=list(robot.TILT_B), source_run=run.dir))
        print(f'saved -> {path}')
        run.ev('saved', path=path)
    run.close()
    print(f'raw data -> {run.dir}/')


if __name__ == '__main__':
    main()
