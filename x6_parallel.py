"""X6: align parallel to the wall, standing still (stage 8). Needs the A / P probe firmware.

Run from code/, robot on the floor, WiFi joined, wall on the LEFT:
    python3 x6_parallel.py                 # 10 rounds, then a 100 mm walk to measure the side slip
    python3 x6_parallel.py --walk 0        # alignment only

Why not "probe, walk, probe": walking slips sideways (~16 deg to the right with the hot-glue
toes), which the gyro cannot see, so the angle came out ~2x too big. Now L2 probes twice
without walking: toe 60 mm forward (A) and 60 mm back (P); angle = atan2(gapA - gapP, 120).

Each round:
  1. place the robot with the L2 toe ~25 mm from the wall (probe unreliable past ~50 mm gap)
     at a start angle you type in (deg, + = nose pointing AWAY from the wall)
  2. wall_angle() -> est;  turn(+est) on the gyro;  wall_angle() again -> residual
  3. (--walk L) probe L, walk L mm straight (heading held), probe L:
     slip = atan2(gap2 - gap1, walked) = how far walking drifts away from the wall (deg)
Pass if |residual| <= 3 deg. Rounds with start angle 0 also tell ANGLE_ZERO (utils/robot.py),
and the slip column tells DRIFT_DEG. Results -> logs/x6_<date>_<time>.csv.
"""
import argparse
import csv
import math
import os
import time

from utils.esp_link import add_link_args, open_link
from utils.robot import Robot

NAN = float('nan')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--n', type=int, default=10, help='rounds')
    ap.add_argument('--walk', type=float, default=100, help='mm walked to measure the slip, 0 = skip')
    add_link_args(ap)
    args = ap.parse_args()

    bot = Robot(open_link(args))
    print(f'frames -> {bot.log_path}')
    os.makedirs('logs', exist_ok=True)
    out_path = os.path.join('logs', time.strftime('x6_%Y%m%d_%H%M%S.csv'))
    rows = []
    try:
        bot.ready()
        for k in range(1, args.n + 1):
            s = input(f'\n[{k}/{args.n}] start angle deg (+ = away from wall), q = quit: ').strip()
            if s.lower() == 'q':
                break
            true0 = float(s)
            a = bot.wall_angle()
            if a is None:
                print('  a probe missed the wall: put the toe closer (~25 mm) and redo this round')
                continue
            turned = bot.turn(a['deg'])
            b = bot.wall_angle()
            res = b['deg'] if b else NAN
            print(f"  gapA {a['gap_a']:.0f} gapP {a['gap_p']:.0f} mm: est {a['deg']:+.1f} deg (true {true0:+.0f}), "
                  f"turned {turned:+.1f};  residual {res:+.1f} deg  {'PASS' if abs(res) <= 3 else 'FAIL'}")
            g1 = g2 = walked = slip = NAN
            if args.walk > 0 and b:
                r1 = bot.probe('L')
                walked = bot.walk(args.walk)
                r2 = bot.probe('L')
                if r1['contact'] and r2['contact']:
                    g1, g2 = r1['gap'], r2['gap']
                    slip = math.degrees(math.atan2(g2 - g1, walked))
                    print(f'  walk {walked:.0f} mm: gap {g1:.0f} -> {g2:.0f} mm, slip {slip:+.1f} deg (+ = away from wall)')
                else:
                    print('  slip probe missed the wall (drifted too far?)')
            rows.append(dict(round=k, true0=true0, gap_a=round(a['gap_a'], 1), gap_p=round(a['gap_p'], 1),
                             est=round(a['deg'], 2), turned=round(turned, 2), residual=round(res, 2),
                             gap1=round(g1, 1), gap2=round(g2, 1), walked=round(walked, 1), slip=round(slip, 2),
                             t=time.strftime('%H:%M:%S')))
    except (TimeoutError, RuntimeError) as e:
        print(f'\n{e}')
    except KeyboardInterrupt:
        print()
    finally:
        if rows:
            with open(out_path, 'w', newline='') as fh:
                w = csv.DictWriter(fh, fieldnames=list(rows[0]))
                w.writeheader()
                w.writerows(rows)
            print(f'\n{len(rows)} rounds -> {out_path}')
        try:
            bot.close()
        except SystemExit:
            pass


if __name__ == '__main__':
    main()
