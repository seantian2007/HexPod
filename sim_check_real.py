"""Real-robot moves to check the MuJoCo sim against (Dec 18): ground truth by tape measure.

The same moves as sim/gait_stats.py, each repeated --trials times, so the sim's distribution of
"true - commanded" can be compared with the real one, and the IK model (true = commanded) with both.

Run from code/, robot on the floor with ~1 m clear in front and to both sides, WiFi joined:
    python3 sim_check_real.py                 # all moves, 3 trials each (~15 min)
    python3 sim_check_real.py --moves walk    # only the walks
    python3 sim_check_real.py --trials 2

How to measure (once per trial):
  1. Before the move: put a small piece of tape on the floor straight below the reference
     point = the front edge of the battery plate, at the middle (where the red head marker is).
  2. After the move: measure where that point is now, relative to the tape:
     FORWARD = along the robot's heading at the START of the move (+ = ahead),
     LEFT    = sideways (+ = to the robot's left at the start).
     Easiest: lay the tape measure along the start heading through the tape mark.
  The heading change comes from the gyro, no need to measure it.
  Typing Enter without a number skips that trial (it is still logged, without truth).

Output: logs/simcheck_<date>_<time>/ with moves.csv (one row per trial: command, odometry,
gyro, your tape numbers) and the 50 Hz frame log, so the sim can replay the exact same sticks.
"""
import argparse
import csv
import math
import os
import time

from utils.esp_link import add_link_args, open_link
from utils.robot import Robot

REF_X = 90.0       # mm, reference point ahead of the body centre (front edge of the battery plate)

MOVES = {
    'walk':   [('walk', 300.0)],
    'short':  [('walk', 50.0)],
    'strafe': [('strafe', 150.0), ('strafe', -150.0)],
    'turn':   [('turn', 90.0), ('turn', -90.0)],
}


def ask(prompt):
    while True:
        s = input(prompt).strip()
        if s.lower() == 'q':
            raise KeyboardInterrupt
        if s == '':
            return None
        try:
            return float(s)
        except ValueError:
            print('  a number in mm please (Enter = skip, q = quit)')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--moves', default='walk,strafe,turn', help='comma list of: ' + ', '.join(MOVES))
    ap.add_argument('--trials', type=int, default=3)
    ap.add_argument('--gait', choices=['tripod', 'ripple', 'wave'], default='ripple')
    add_link_args(ap)
    a = ap.parse_args()

    folder = os.path.join('logs', time.strftime('simcheck_%Y%m%d_%H%M%S'))
    os.makedirs(folder, exist_ok=True)
    bot = Robot(open_link(a), folder=folder, gait=a.gait)
    path = os.path.join(folder, 'moves.csv')
    cols = ['move', 'cmd', 'trial', 'gait', 'frame0', 'frame1', 'odo_dx', 'odo_dy', 'odo_dyaw',
            'gyro_dyaw', 'ref_fwd_mm', 'ref_left_mm', 'centre_fwd_mm', 'centre_left_mm', 'seconds']
    f = open(path, 'w', newline='')
    w = csv.DictWriter(f, fieldnames=cols)
    w.writeheader()
    try:
        bot.ready()
        for group in a.moves.split(','):
            for mv, amt in MOVES[group]:
                for k in range(1, a.trials + 1):
                    input(f'\n[{mv} {amt:+.0f}, trial {k}/{a.trials}] put the robot where there is room, tape the '
                          'reference point, Enter (q = quit): ')
                    time.sleep(1.0)
                    f0 = bot._frame()
                    yaw0 = f0['imu_yaw']
                    t0 = time.time()
                    if mv == 'walk':
                        bot.walk(amt)
                    elif mv == 'strafe':
                        bot.strafe(amt)
                    else:
                        bot.turn(amt, comp=False)
                    time.sleep(0.5)
                    f1 = bot._frame()
                    dyaw = f1['imu_yaw'] - yaw0
                    a0 = math.radians(f0['odo_yaw'])
                    ox, oy = f1['odo_x'] - f0['odo_x'], f1['odo_y'] - f0['odo_y']
                    odx, ody = math.cos(a0) * ox + math.sin(a0) * oy, -math.sin(a0) * ox + math.cos(a0) * oy
                    print(f'  odometry: {odx:+.0f} mm forward, {ody:+.0f} mm left, gyro {dyaw:+.1f} deg')
                    fwd = ask('  reference point moved FORWARD mm (- = back, Enter = skip): ')
                    left = ask('  reference point moved LEFT mm (- = right): ') if fwd is not None else None
                    cf = cl = None
                    if fwd is not None and left is not None:
                        # the reference point is REF_X ahead of the centre: undo the part the turn moved it
                        d = math.radians(dyaw)
                        cf = fwd - REF_X * (math.cos(d) - 1)
                        cl = left - REF_X * math.sin(d)
                        print(f'  -> body centre moved {cf:+.0f} mm forward, {cl:+.0f} mm left')
                    w.writerow(dict(move=mv, cmd=amt, trial=k, gait=a.gait, frame0=int(f0['frame']),
                                    frame1=int(f1['frame']), odo_dx=round(odx, 1), odo_dy=round(ody, 1),
                                    odo_dyaw=round(f1['odo_yaw'] - f0['odo_yaw'], 2), gyro_dyaw=round(dyaw, 2),
                                    ref_fwd_mm=fwd, ref_left_mm=left,
                                    centre_fwd_mm=None if cf is None else round(cf, 1),
                                    centre_left_mm=None if cl is None else round(cl, 1),
                                    seconds=round(time.time() - t0, 1)))
                    f.flush()
    except KeyboardInterrupt:
        print('\nstopped')
    finally:
        f.close()
        bot.close()
        print(f'saved {path}')


if __name__ == '__main__':
    main()
