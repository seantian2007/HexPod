"""Sweep a few HexSim parameters on the moves of sim_check_real.py (walk 300, strafe +-150, turn +-90),
no randomization, to see which settings come close to the overhead-video truth of Dec 18.

    python -m sim.sweep_real --kp 20,40 --backlash 0,2,4
"""
import argparse, itertools, json
from .gait_stats import body_err                 # imports utils.robot first and patches get_ready
from .harness import make_link
from utils.robot import Robot
MOVES = [('walk', 300.0), ('strafe', 150.0), ('strafe', -150.0), ('turn', 90.0), ('turn', -90.0)]


def run(kp, backlash, friction=0.8, gait='ripple', seed=1, randomize=False):
    link, clock = make_link('mj', walls=None, seed=seed, gait=gait, max_speed=60.0, randomize=randomize,
                            kp=kp, backlash_deg=backlash, friction=friction)
    bot = Robot(link, record=False, gait=gait)
    clock.sleep(1.0)
    out = {}
    for mv, amt in MOVES:
        p0 = (link.X, link.Y, link.yaw)
        if mv == 'walk':
            bot.walk(amt)
        elif mv == 'strafe':
            bot.strafe(amt)
        else:
            bot.turn(amt, comp=False)
        clock.sleep(0.5)
        out[f'{mv} {amt:+.0f}'] = [round(float(x), 1) for x in body_err(p0, (link.X, link.Y, link.yaw), mv, amt)]
    link._stop.set()
    return out


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--kp', default='20')
    ap.add_argument('--backlash', default='0', help="comma list; each a total play in deg, or coxa/femur/tibia")
    ap.add_argument('--friction', default='0.8')
    ap.add_argument('--out', default=None)
    a = ap.parse_args()
    res = []
    bls = [tuple(map(float, b.split('/'))) if '/' in b else float(b) for b in a.backlash.split(',')]
    for kp, bl, mu in itertools.product(map(float, a.kp.split(',')), bls, map(float, a.friction.split(','))):
        r = run(kp, bl, mu)
        print(f'kp {kp:4.0f} backlash {bl} mu {mu:.2f}  ' + '  '.join(f'{k}: {[float(x) for x in v]}' for k, v in r.items()), flush=True)
        res.append(dict(kp=kp, backlash=bl, friction=mu, err=r))
    if a.out:
        json.dump(res, open(a.out, 'w'), indent=1)
