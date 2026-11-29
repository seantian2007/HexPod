"""A/P zero calibration (stage 8, X8): what does wall_angle() read when the robot is REALLY parallel?

Why: run 211643 + its video (2026-11-28): the robot stood parallel, A/P read -9.4 deg twice
(A ext 35.6/35.6, P 54.4/54.0), the turn made the body ~10 deg crooked. Earlier runs read
-11.6 / -22 / +9.4. Is that a CONSTANT offset (-> fix ANGLE_ZERO, like DRIFT_DEG for walking)
or a reading that jumps around (-> the measurement itself is broken)?

Run from code/, robot on the floor next to a FLAT, straight wall (wall on the LEFT), WiFi joined:
    python3 ap_cal.py                    # 3 trials x 4 rounds, rounds alternate A->P and P->A
    python3 ap_cal.py --trials 5 --rounds 4
    python3 ap_cal.py --span 200         # distance between your two ruler points (see below)

Each trial:
  1. Place the robot parallel to the wall, L2 toe about 20-30 mm from the wall.
     (Lift it and place it again for every trial: placement error is part of the test.)
  2. Optional but better: with a ruler, measure the wall distance at two points on the body
     `--span` mm apart along the body (e.g. front and rear corner of the battery plate).
     Then the script knows the TRUE angle instead of assuming 0.
  3. The robot does --rounds A/P measurements WITHOUT turning or walking.
     Rounds alternate the order (A first, then P first): if one probe pushes the body,
     the two orders disagree.

Prints every probe, and at the end: mean/std of the raw angle, A-first vs P-first, and the
ANGLE_ZERO to put in utils/robot.py. Results -> logs/apcal_<date>_<time>.csv
"""
import argparse
import csv
import math
import os
import statistics
import time

from utils.esp_link import add_link_args, open_link
from utils.robot import ANGLE_ZERO, PROBE_DX, Robot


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
            print('  a number please (Enter = skip, q = quit)')


def raw_deg(gap_a, gap_p):
    """wall_angle() WITHOUT the ANGLE_ZERO correction; + = nose away from the wall (front farther)."""
    return math.degrees(math.atan2(gap_a - gap_p, 2 * PROBE_DX))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--trials', type=int, default=3, help='placements (lift + place again each time)')
    ap.add_argument('--rounds', type=int, default=4, help='A/P measurements per placement, order alternates')
    ap.add_argument('--span', type=float, default=150.0,
                    help='mm between your two ruler points along the body (front / rear)')
    add_link_args(ap)
    a = ap.parse_args()

    bot = Robot(open_link(a))
    os.makedirs('logs', exist_ok=True)
    out = os.path.join('logs', time.strftime('apcal_%Y%m%d_%H%M%S.csv'))
    rows = []
    try:
        bot.ready()
        for k in range(1, a.trials + 1):
            input(f'\n[trial {k}/{a.trials}] place the robot parallel to the wall, toe ~20-30 mm away, Enter (q = quit): ')
            front = ask(f'  ruler: wall distance at the FRONT point, mm (Enter = skip, assume parallel): ', allow_blank=True)
            rear = ask('  ruler: wall distance at the REAR point, mm: ') if front is not None else None
            # + = nose away from the wall, same sign as wall_angle()
            true = math.degrees(math.atan2(front - rear, a.span)) if front is not None else 0.0
            yaw0 = bot.yaw()
            for r in range(1, a.rounds + 1):
                order = 'AP' if r % 2 == 1 else 'PA'
                res = {}
                for side in order:
                    res[side] = bot.probe(side)
                pa, pp = res['A'], res['P']
                ok = pa['contact'] and pp['contact']
                deg = raw_deg(pa['gap'], pp['gap']) if ok else None
                rows.append(dict(trial=k, round=r, order=order, true_deg=round(true, 2),
                                 ext_a=pa['ext'], ext_p=pp['ext'],
                                 gap_a=round(pa['gap'], 1) if pa['contact'] else None,
                                 gap_p=round(pp['gap'], 1) if pp['contact'] else None,
                                 raw_deg=round(deg, 2) if ok else None,
                                 err_deg=round(deg - true, 2) if ok else None,
                                 peak_a=pa['peak'], peak_p=pp['peak'], by_a=pa['by'], by_p=pp['by'],
                                 yaw=round(bot.yaw() - yaw0, 2)))
                if ok:
                    print(f'  round {r} ({order} first): A ext {pa["ext"]:5.1f} gap {pa["gap"]:5.1f} | '
                          f'P ext {pp["ext"]:5.1f} gap {pp["gap"]:5.1f} | raw {deg:+5.1f} deg '
                          f'(true {true:+.1f}, error {deg - true:+.1f}) | yaw moved {bot.yaw() - yaw0:+.1f}')
                else:
                    print(f'  round {r} ({order} first): A contact={pa["contact"]} P contact={pp["contact"]} '
                          f'-> no angle (move the robot closer to the wall)')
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
            print(f'\n{len(rows)} rounds -> {out}')
            err = [r['err_deg'] for r in rows if r['err_deg'] is not None]
            if len(err) >= 2:
                print(f'error (raw - true): mean {statistics.mean(err):+.1f} deg, std {statistics.stdev(err):.1f}, '
                      f'range {min(err):+.1f} .. {max(err):+.1f}  ({len(err)} rounds)')
                for o in ('AP', 'PA'):
                    e = [r['err_deg'] for r in rows if r['order'] == o and r['err_deg'] is not None]
                    if e:
                        print(f'  {o[0]} first: mean {statistics.mean(e):+.1f} deg ({len(e)} rounds)')
                per = {}
                for r in rows:
                    if r['err_deg'] is not None:
                        per.setdefault(r['trial'], []).append(r['err_deg'])
                means = [statistics.mean(v) for v in per.values()]
                print('  per placement: ' + ', '.join(f'{m:+.1f}' for m in means))
                print(f'ANGLE_ZERO: now {ANGLE_ZERO}  ->  measured {statistics.mean(err):+.1f}   (utils/robot.py)')
                if statistics.stdev(err) > 2.0 or (len(means) > 1 and max(means) - min(means) > 3.0):
                    print('WARNING: the readings scatter by more than a couple of degrees -> not a constant offset;\n'
                          '         changing ANGLE_ZERO alone will not fix A/P. Send me the log.')
        try:
            bot.close()
        except SystemExit:
            pass


if __name__ == '__main__':
    main()
