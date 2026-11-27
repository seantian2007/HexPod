"""X7: wall height with side probes at rising toe heights (stage 8). Needs the X7 firmware
(side L may lift up to 150 mm; above ~55 mm the toe moves out while it goes up,
and above 60 mm the body first slides 30 mm right, X7b).

Run from code/, robot on the floor, WiFi joined, wall on the LEFT, robot parallel to it,
L2 toe ~25 mm from the wall:
    python3 x7_height.py                       # sweep 30/50/70/90 mm, stop at the first miss
    python3 x7_height.py --all                 # probe every height even after a miss (X7a)
    python3 x7_height.py --heights 15,30,45,60   # real toe heights; the lift sent is lift_for(h)
    python3 x7_height.py --all --raw --heights 30,35,40,45,50   # commanded lifts (offset calibration)

Each round you type the true wall height in mm (0 = no wall, for the free-air check).
The wall top is reported as "between lo and hi": lo = highest touch, hi = first miss.
A round is right if lo <= true height < hi. Results -> logs/x7_<date>_<time>.csv
"""
import argparse
import csv
import os
import time

from utils.esp_link import add_link_args, open_link
from utils.robot import HEIGHTS, Robot, can_reach, lift_for


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--n', type=int, default=10, help='rounds')
    ap.add_argument('--heights', default=','.join(map(str, HEIGHTS)), help='real toe heights in mm, low to high')
    ap.add_argument('--raw', action='store_true', help='heights are commanded lifts (no lift_for() correction)')
    ap.add_argument('--all', action='store_true', help='do not stop at the first miss')
    add_link_args(ap)
    args = ap.parse_args()
    heights = [float(h) for h in args.heights.split(',')]

    bot = Robot(open_link(args))
    print(f'frames -> {bot.log_path}')
    os.makedirs('logs', exist_ok=True)
    out_path = os.path.join('logs', time.strftime('x7_%Y%m%d_%H%M%S.csv'))
    rows = []
    try:
        bot.ready()
        for k in range(1, args.n + 1):
            s = input(f'\n[{k}/{args.n}] true wall height mm (0 = no wall), q = quit: ').strip()
            if s.lower() == 'q':
                break
            true_h = float(s)
            if args.all:
                hits, last, limit = [], None, None
                for h in heights:
                    lift = h if args.raw else lift_for(h)
                    if last is not None and not can_reach(lift, last):
                        limit = h          # out of reach at this wall distance: a miss means nothing
                        break
                    r = bot.probe('L', lift_mm=lift)
                    hits.append((h, r['contact'], r['ext']))
                    if r['contact']:
                        last = r['ext']
                touched = [h for h, c, _ in hits if c]
                lo = max(touched) if touched else 0
                higher = [h for h, c, _ in hits if not c and h > lo]
                res = dict(lo=lo, hi=min(higher) if higher else None, hits=hits, limit=limit)
            else:
                res = bot.wall_height(heights)
            hi = res['hi'] if res['hi'] is not None else float('inf')
            ok = res['lo'] <= true_h < hi if true_h > 0 else res['lo'] == 0
            limit = res.get('limit')
            # stopped by can_reach below the true top: no answer, not a pass (ok = -1)
            if limit is not None and true_h >= limit:
                ok = -1
            for h, c, e in res['hits']:
                print(f'  toe at {h:.0f} mm: {"touch" if c else "no wall"}  ext {e:.1f}')
            if res.get('limit'):
                print(f"  {res['limit']:.0f} mm not tried: the toe cannot reach that high at this wall distance")
            print(f"  wall top between {res['lo']:.0f} and {'top' if res['hi'] is None else f'{hi:.0f}'} mm "
                  f"(true {true_h:.0f})  ->  {'OK' if ok == 1 else 'WRONG' if not ok else 'NO ANSWER (out of reach)'}")
            for h, c, e in res['hits']:
                rows.append(dict(round=k, true_h=true_h, probe_h=h, contact=int(c), ext=e,
                                 lo=res['lo'], hi=res['hi'], limit=limit, ok=int(ok), t=time.strftime('%H:%M:%S')))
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
            print(f'\n{len(rows)} probes -> {out_path}')
        try:
            bot.close()
        except SystemExit:
            pass


if __name__ == '__main__':
    main()
