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
    python3 x3_odo.py roundtrip        # X9 (2026-11-29): 10 x walk(50) out, turn 180, 10 x walk(50)
                                       # back over the SAME floor strip: is the scale the floor slope?
    python3 x3_odo.py tilt             # X9: stand at 4 headings 90 deg apart -> TILT_B (IMU offset)

Since 2026-11-29 walk() takes its scale from the floor slope (utils/robot.py odo_scale()).
--odo fixed goes back to ODO_SCALE. Every trial also records the slope it stood on and the
scale the slope model predicts, so one run checks the model whichever --odo is used.

roundtrip: put the robot at one end of a floor strip (X8 wall B, then the open floor / wall D).
If the scale is the slope, the two directions differ (downhill > 1, uphill < 1) and follow
SCALE_S0 + SCALE_K * slope; if it is the floor material, both directions give the same scale.

How to measure: stick a piece of tape on the floor under a fixed point of the body
(e.g. a pencil mark straight below the front edge of the battery plate), line a tape
measure along the motion direction, and after the motion measure where that point is now.
The script prints the raw (uncorrected) odometry; you type the real distance.
Results -> logs/x3odo_<mode>_<date>_<time>.csv, plus the new scale to put in utils/robot.py.
"""
import argparse
import csv
import itertools
import math
import os
import statistics
import time

from utils.esp_link import add_link_args, open_link
from utils.robot import (ODO_SCALE, SCALE_K, SCALE_RANGE, SCALE_S0, STRAFE_SCALE_L, STRAFE_SCALE_R, TILT_B,
                         GRAVITY, Robot, clip)

CONST = {'steps': ('ODO_SCALE (short steps)', ODO_SCALE), 'long': ('ODO_SCALE (long walk)', ODO_SCALE),
         'roundtrip': ('walk scale (both directions)', ODO_SCALE),
         'left': ('STRAFE_SCALE_L', STRAFE_SCALE_L), 'right': ('STRAFE_SCALE_R', STRAFE_SCALE_R)}


def model_scale(slope):
    """What utils/robot.py odo_scale() predicts for this downhill slope (deg)."""
    return None if slope is None else clip(SCALE_S0 + SCALE_K * slope, *SCALE_RANGE)


def r3(v):
    return None if v is None else round(v, 3)


def tilt(bot, a):
    """Stand a.wait s at 4 headings 90 deg apart (turning left). A floor slope turns with the heading
    and averages out over the 4; the IMU's own tilt in the body does not: mean (ax, ay) = TILT_B."""
    rows = []
    input('\n[tilt] robot on the X8 floor, room to turn in place. Enter (q = quit): ')
    yaw0 = bot.yaw()
    for k in range(4):
        acc = bot.standing_accel(a.wait)
        if acc is None:
            raise RuntimeError('no standing frames: is recording on / is this the X8 firmware?')
        ax, ay, n = acc
        rows.append(dict(heading=round(bot.yaw() - yaw0, 1), ax=round(ax, 4), ay=round(ay, 4), frames=n))
        print(f'  heading {rows[-1]["heading"]:+6.1f} deg: ax {ax:+.3f}  ay {ay:+.3f} m/s^2  ({n} frames)')
        if k < 3:
            bot.turn(90, comp=False)
    bx = statistics.mean(r['ax'] for r in rows)
    by = statistics.mean(r['ay'] for r in rows)
    for r in rows:      # the floor slope at each heading, with the new offset
        r['down_deg'] = round(-math.degrees(math.asin(clip((r['ax'] - bx) / GRAVITY, -1, 1))), 2)
        # ay < by = the left side is lower (the specific force points up, the body y axis tilts down)
        r['left_down_deg'] = round(-math.degrees(math.asin(clip((r['ay'] - by) / GRAVITY, -1, 1))), 2)
    print(f'\nTILT_B = ({bx:.3f}, {by:.3f})   # now {TILT_B} -> utils/robot.py')
    print('floor slope at each heading with it (deg, + = downhill ahead / downhill to the left):')
    for r in rows:
        print(f'  heading {r["heading"]:+6.1f}: ahead {r["down_deg"]:+.2f}  left {r["left_down_deg"]:+.2f}')
    return rows


def roundtrip_summary(rows):
    for d in ('out', 'back'):
        rr = [r for r in rows if r['dir'] == d]
        if not rr:
            continue
        sc = sum(r['real_mm'] for r in rr) / sum(r['raw_mm'] for r in rr)
        sl = [r['slope_deg'] for r in rr if r['slope_deg'] is not None]
        slm = statistics.mean(sl) if sl else None
        pred = model_scale(slm)
        print(f'  {d:4s}: measured scale {sc:.3f} over {len(rr)} trials, floor {slm:+.2f} deg downhill, '
              f'model {pred:.3f}' if slm is not None else f'  {d:4s}: measured scale {sc:.3f} (no slope)')
    print('  slope explains it if out and back differ in the direction the model says;'
          ' the floor material if they agree.')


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
    ap.add_argument('mode', choices=['steps', 'long', 'roundtrip', 'left', 'right', 'turn', 'tilt'])
    ap.add_argument('--trials', type=int, default=3)
    ap.add_argument('--n', type=int, default=None, help='moves per trial (steps 10, left/right 5)')
    ap.add_argument('--step', type=float, default=None, help='mm per move (steps 50, long 500, strafe 30)')
    ap.add_argument('--comp', action='store_true', help='turn: apply the TURN_SHIFT compensation (check it is ~0)')
    ap.add_argument('--x8', action='store_true', help='steps: probe F before every step and L every 2nd, as x8_follow')
    ap.add_argument('--drift', type=float, default=None, help='walk drift_deg (default: robot.DRIFT_DEG, as in X8)')
    ap.add_argument('--odo', choices=['slope', 'fixed'], default='slope',
                    help='walk scale: from the floor slope (default) or ODO_SCALE')
    ap.add_argument('--gait', choices=['tripod', 'ripple', 'wave'], default='tripod',
                    help='walking gait (Dec 15: ripple to test the per-call start/stop surge)')
    ap.add_argument('--wait', type=float, default=3.0, help='tilt: seconds standing at each heading')
    add_link_args(ap)
    a = ap.parse_args()
    n = a.n or {'steps': 10, 'long': 1, 'roundtrip': 10, 'left': 5, 'right': 5, 'turn': 1, 'tilt': 4}[a.mode]
    step = a.step or {'steps': 50, 'long': 500, 'roundtrip': 50, 'left': 30, 'right': 30, 'turn': 90, 'tilt': 90}[a.mode]

    bot = Robot(open_link(a), gait=a.gait)
    print(f'gait: {a.gait}')
    bot.odo_mode = a.odo
    if a.drift is not None:
        bot.drift_deg = a.drift
    os.makedirs('logs', exist_ok=True)
    out = os.path.join('logs', time.strftime(f'x3odo_{a.mode}{"_x8" if a.x8 else ""}_%Y%m%d_%H%M%S.csv'))
    rows = []
    try:
        bot.ready()
        if a.mode == 'tilt':
            rows = tilt(bot, a)
            return
        legs = ('out', 'back') if a.mode == 'roundtrip' else (None,)
        for j, (k, leg) in enumerate(itertools.product(range(1, a.trials + 1), legs)):
            if leg is not None and j > 0:          # roundtrip: turn round, walk the same strip the other way
                print(f'\n[trial {k}/{a.trials}, {leg}] turning 180 deg in place')
                bot.turn(180, comp=False)
                input('  mark the reference point again where it is now, Enter (q = quit): ')
            else:
                input(f'\n[trial {k}/{a.trials}{", " + leg if leg else ""}] line the robot up, '
                      'mark the reference point, Enter (q = quit): ')
            heading = bot.yaw()
            slope = None
            if a.mode in ('steps', 'long', 'roundtrip'):
                acc = bot.standing_accel(2.0)            # the floor under the start of this trial
                if acc is not None:
                    slope = -math.degrees(math.asin(clip((acc[0] - TILT_B[0]) / GRAVITY, -1, 1)))
                    print(f'  floor {slope:+.2f} deg downhill ahead -> model scale {model_scale(slope):.3f}')
            raw, est, t0 = 0.0, 0.0, time.time()
            for i in range(n):
                if a.mode in ('steps', 'long', 'roundtrip'):
                    if a.x8:                                  # as x8_follow: front probe every step, side every 2nd
                        bot.probe('F', max_mm=80, lift_mm=30, v_fast=40, slow_from=80)
                        if i % 2 == 0:
                            bot.probe('L')
                    e = bot.walk(step, heading=heading)      # returns raw * the scale this walk used
                    raw += e / bot.last_scale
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
            used = f'odo {a.odo}, mean scale {est / raw:.3f}' if raw else f'odo {a.odo}'
            print(f'  raw odometry {raw:.0f} mm, robot thought {est:.0f} mm ({used}), '
                  f'heading error at the end {yaw_err:+.1f} deg, {dt:.0f} s')
            real = ask('  REAL distance along the motion direction, mm: ')
            side = ask('  real sideways offset mm (left +, Enter = skip): ', allow_blank=True)
            rows.append(dict(trial=k, mode=a.mode + ('_x8' if a.x8 else ''), dir=leg, n=n, step=step,
                             raw_mm=round(raw, 1), robot_mm=round(est, 1), real_mm=real, side_mm=side,
                             scale=round(real / raw, 3) if raw else None, odo=a.odo,
                             slope_deg=r3(slope), model_scale=r3(model_scale(slope)),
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
            if a.mode == 'tilt':
                pass
            elif a.mode == 'turn':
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
                if a.mode == 'roundtrip':
                    roundtrip_summary(rows)
                elif any(r['slope_deg'] is not None for r in rows):
                    m = [r['model_scale'] for r in rows if r['model_scale'] is not None]
                    print(f'slope model predicted {min(m):.3f}-{max(m):.3f} for these trials')
        try:
            bot.close()
        except SystemExit:
            pass


if __name__ == '__main__':
    main()
