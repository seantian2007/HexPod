"""X3 redo: odometry scale calibration with the rubber toes (stage 8, before the X8 report).

The robot's map is only as good as "commanded distance x scale = real distance".
Run 163441 + the video showed the scales are stale (walk 0.85 -> really ~1.15,
strafe left 0.4 -> ~0.75), and that short steps and one long walk differ.
This script measures each motion the way x8_follow uses it.

Run from code/, robot on the floor, WiFi joined, ~1 m clear in the test direction:
    python3 x3_odo.py steps            # 10 x walk(50), as along a wall   (default 3 trials)
    python3 x3_odo.py long             # one walk(500), as in the convex-corner moves
    python3 x3_odo.py left             # 5 x strafe(+30 mm), toward the wall
    python3 x3_odo.py right            # 5 x strafe(-30 mm)
    python3 x3_odo.py turn             # turn +90 in place: how far does the body centre move? (no compensation)
    python3 x3_odo.py turn --step -90  # right turn (the concave corner one)
    python3 x3_odo.py turn --step -90 --comp   # with TURN_SHIFT compensation: should now be ~0
    python3 x3_odo.py steps --trials 5 --n 8 --step 50
    python3 x3_odo.py steps --x8       # same 10 x 50, but with the X8 probes in between:
                                       # front probe F before every step, side probe L every 2nd
                                       # (in free air, no wall needed): do the probes move the body?

How to measure: stick a piece of tape on the floor under a fixed point of the body
(e.g. a pencil mark straight below the front edge of the battery plate), line a tape
measure along the motion direction, and after the motion measure where that point is now.
The script prints the raw (uncorrected) odometry; you type the real distance.
Results -> logs/x3odo_<mode>_<date>_<time>.csv, plus the new scale to put in utils/robot.py.
"""
import argparse
import csv
import math
import os
import statistics
import time

from utils.esp_link import add_link_args, open_link
from utils.robot import ODO_SCALE, STRAFE_SCALE_L, STRAFE_SCALE_R, Robot

CONST = {'steps': ('ODO_SCALE (short steps)', ODO_SCALE), 'long': ('ODO_SCALE (long walk)', ODO_SCALE),
         'left': ('STRAFE_SCALE_L', STRAFE_SCALE_L), 'right': ('STRAFE_SCALE_R', STRAFE_SCALE_R)}


def ask(prompt, allow_blank=False):
    while True:
        s = input(prompt).strip()
        if s.lower() == 'q':
            raise KeyboardInterrupt
        if allow_blank and s == '':
            return None
        try:
            return float(s)
        except ValueError:
            print('  a number please (q = quit)')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('mode', choices=['steps', 'long', 'left', 'right', 'turn'])
    ap.add_argument('--trials', type=int, default=3)
    ap.add_argument('--n', type=int, default=None, help='moves per trial (steps 10, left/right 5)')
    ap.add_argument('--step', type=float, default=None, help='mm per move (steps 50, long 500, strafe 30)')
    ap.add_argument('--comp', action='store_true', help='turn: apply the TURN_SHIFT compensation (check it is ~0)')
    ap.add_argument('--x8', action='store_true', help='steps: probe F before every step and L every 2nd, as x8_follow')
    ap.add_argument('--drift', type=float, default=None, help='walk drift_deg (default: robot.DRIFT_DEG, as in X8)')
    add_link_args(ap)
    a = ap.parse_args()
    n = a.n or {'steps': 10, 'long': 1, 'left': 5, 'right': 5, 'turn': 1}[a.mode]
    step = a.step or {'steps': 50, 'long': 500, 'left': 30, 'right': 30, 'turn': 90}[a.mode]

    bot = Robot(open_link(a))
    if a.drift is not None:
        bot.drift_deg = a.drift
    os.makedirs('logs', exist_ok=True)
    out = os.path.join('logs', time.strftime(f'x3odo_{a.mode}{"_x8" if a.x8 else ""}_%Y%m%d_%H%M%S.csv'))
    rows = []
    try:
        bot.ready()
        for k in range(1, a.trials + 1):
            input(f'\n[trial {k}/{a.trials}] line the robot up, mark the reference point, Enter (q = quit): ')
            heading = bot.yaw()
            raw, est, t0 = 0.0, 0.0, time.time()
            for i in range(n):
                if a.mode in ('steps', 'long'):
                    if a.x8:                                  # as x8_follow: front probe every step, side every 2nd
                        bot.probe('F', max_mm=80, lift_mm=30, v_fast=40, slow_from=80)
                        if i % 2 == 0:
                            bot.probe('L')
                    e = bot.walk(step, heading=heading)      # returns raw * ODO_SCALE
                    raw += e / ODO_SCALE
                    est += e
                elif a.mode in ('left', 'right'):
                    sc = STRAFE_SCALE_L if a.mode == 'left' else STRAFE_SCALE_R
                    e = bot.strafe(step if a.mode == 'left' else -step, heading=heading)
                    raw += abs(e) / sc
                    est += abs(e)
                else:
                    g = bot.turn(step, comp=a.comp)
                    print(f'  gyro turn {g:+.1f} deg')
                print(f'  move {i + 1}/{n}  raw odometry so far {raw:.0f} mm', end='\r')
            dt = time.time() - t0
            yaw_err = bot.yaw() - heading - (step if a.mode == 'turn' else 0)
            print()
            if a.mode == 'turn':
                fwd = ask('  centre moved FORWARD (along the old heading) mm, - = back: ')
                side = ask('  centre moved LEFT mm, - = right: ')
                rows.append(dict(trial=k, mode='turn_comp' if a.comp else 'turn', cmd_deg=step, yaw_err=round(yaw_err, 1),
                                 fwd_mm=fwd, left_mm=side, shift_mm=round(math.hypot(fwd, side), 1), t_s=round(dt, 1)))
                print(f'  -> body centre shifted {math.hypot(fwd, side):.0f} mm during the turn')
                continue
            print(f'  raw odometry {raw:.0f} mm, robot thought {est:.0f} mm (scale {CONST[a.mode][1]}), '
                  f'heading error at the end {yaw_err:+.1f} deg, {dt:.0f} s')
            real = ask('  REAL distance along the motion direction, mm: ')
            side = ask('  real sideways offset mm (left +, Enter = skip): ', allow_blank=True)
            rows.append(dict(trial=k, mode=a.mode + ('_x8' if a.x8 else ''), n=n, step=step, raw_mm=round(raw, 1), robot_mm=round(est, 1),
                             real_mm=real, side_mm=side, scale=round(real / raw, 3) if raw else None,
                             yaw_err=round(yaw_err, 1), t_s=round(dt, 1)))
            print(f'  -> this trial: real / raw = {real / raw:.3f}   (robot error {100 * (est - real) / real:+.0f}%)')
    except (TimeoutError, RuntimeError) as e:
        print(f'\n{e}')
    except KeyboardInterrupt:
        print()
    finally:
        if rows:
            with open(out, 'w', newline='') as fh:
                w = csv.DictWriter(fh, fieldnames=list(rows[0]))
                w.writeheader()
                w.writerows(rows)
            print(f'\n{len(rows)} trials -> {out}')
            if a.mode == 'turn':
                s = [r['shift_mm'] for r in rows]
                print(f'turn shift: mean {statistics.mean(s):.0f} mm, max {max(s):.0f} mm')
                k = 90.0 / abs(step)
                fx = statistics.mean(r['fwd_mm'] for r in rows) * k
                fy = statistics.mean(r['left_mm'] for r in rows) * k
                name = 'TURN_SHIFT_R' if step < 0 else 'TURN_SHIFT_L'
                if a.comp:
                    print(f'with compensation: residual ({fx:+.1f}, {fy:+.1f}) mm per 90 deg (want ~0)')
                else:
                    print(f'{name} = ({fx:.1f}, {fy:.1f})   # mm per 90 deg, frame before the turn -> utils/robot.py')
            else:
                sc = [r['scale'] for r in rows]
                tot = sum(r['real_mm'] for r in rows) / sum(r['raw_mm'] for r in rows)
                spread = f', trials {min(sc):.3f}-{max(sc):.3f}' if len(sc) > 1 else ''
                print(f'{CONST[a.mode][0]}: now {CONST[a.mode][1]}  ->  measured {tot:.3f}{spread}')
        try:
            bot.close()
        except SystemExit:
            pass


if __name__ == '__main__':
    main()
