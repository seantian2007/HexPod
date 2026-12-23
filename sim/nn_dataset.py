"""Simulated per-call dataset for the "is a learned motion model worth training?" question.

Each episode = one robot on one floor, driving a wall-following-like sequence of calls
(walk / steered walk / strafe / back-up / turn), the way utils/robot.py drives them.
Per call we store:
  cmd   what the robot commanded (gait, move type, amount, steer) and the commanded odometry delta
  meas  what the real robot can measure during the call: gyro (yaw change, roll/pitch-rate rms),
        accelerometer (mean tilt, horizontal rms), total servo effort (proxy for the total current)
  floor / robot  the physical parameters (known in sim only: the "oracle")
  res   residual = true body displacement - commanded displacement, in the body frame at the call start

    python -m sim.nn_dataset --episodes 240 --calls 20 --out sim/data/nn_dataset.json
"""
import argparse, json, math
from time import monotonic
from contextlib import contextmanager
import numpy as np
from multiprocessing import Pool
from .fit_bias import make_sim, Drive, body_delta

BIAS = json.load(open(__file__.rsplit('/', 1)[0] + '/data/fit_cma_run2_final.json'))
BIAS = BIAS.get('params', BIAS)

MOVES = ['walk', 'steer', 'strafe', 'back', 'turn', 'long']
P_MOVES = [0.15, 0.35, 0.15, 0.10, 0.15, 0.10]


class Recorder:
    """Wraps HexSim.frame to accumulate the measurable signals of one call, and adds servo jitter."""
    def __init__(self, sim, rng, jitter_deg=0.3):
        self.s, self.rng, self.j = sim, rng, jitter_deg
        self.z0 = sim.params['zero_deg'].copy()
        self.orig = sim.frame
        sim.frame = self.frame
        self.clear()

    def clear(self):
        self.gyro, self.acc, self.eff = [], [], []

    def frame(self, lx=0.0, ly=0.0, rx=0.0):
        self.s.params['zero_deg'] = self.z0 + self.rng.normal(0, self.j, 18)
        out = self.orig(lx, ly, rx)
        imu = self.s.imu()
        self.gyro.append(imu['gyro'])
        self.acc.append(imu['acc'])
        self.eff.append(np.abs(self.s.data.actuator_force).sum())
        return out

    def features(self):
        g = np.degrees(np.array(self.gyro)) if self.gyro else np.zeros((1, 3))
        a = np.array(self.acc) if self.acc else np.zeros((1, 3))
        e = np.array(self.eff) if self.eff else np.zeros(1)
        n = len(g)
        return [n * 0.02,                                     # call duration, s
                g[:, 2].sum() * 0.02,                         # gyro yaw change, deg
                g[:, 2].std(), np.sqrt((g[:, 0] ** 2).mean()), np.sqrt((g[:, 1] ** 2).mean()),
                a[:, 0].mean(), a[:, 1].mean(), a[:, 2].mean(),   # tilt (gravity direction)
                a[:, 0].std(), a[:, 1].std(), a[:, 2].std(),
                e.mean(), e.std(), np.percentile(e, 95)]


MEAS_NAMES = ['dur', 'gyro_dyaw', 'gyro_z_sd', 'gyro_x_rms', 'gyro_y_rms', 'acc_x', 'acc_y', 'acc_z',
              'acc_x_sd', 'acc_y_sd', 'acc_z_sd', 'eff_mean', 'eff_sd', 'eff_p95']


def draw_world(rng):
    gait = 'ripple' if rng.random() < 0.7 else 'tripod'
    iso = rng.random() < 0.5
    mx = rng.uniform(0.3, 1.0)
    my = mx if iso else rng.uniform(0.3, 1.0)
    floor = dict(mu_x=mx, mu_y=my, soft=rng.uniform(0.002, 0.02),
                 slope=rng.uniform(0, 1.5), slope_dir=rng.uniform(0, 360), carpet_dir=rng.uniform(0, 180))
    b = dict(BIAS)
    for j in range(18):
        b[f'z{j}'] = b.get(f'z{j}', 0.0) + rng.normal(0, 0.5)
    k_bl, k_kp = rng.uniform(0.7, 1.3), rng.uniform(0.8, 1.2)
    b['bl_c'] *= k_bl
    b['kp'] *= k_kp
    b.update(mu_x=mx, mu_y=my, soft=floor['soft'], slope=floor['slope'], slope_dir=floor['slope_dir'], yaw_t=0.0)
    robot = dict(k_bl=k_bl, k_kp=k_kp)
    return gait, b, floor, robot


class RobotDrive:
    def __init__(self, bot, link):
        self.bot = bot
        self.link = link

    def snapshot(self):
        with self.link._lock:
            return self.link.sim.true_pose(), self.link.sim.odo.copy()

    def lin(self, amount, side, steer_deg=0.0):
        self.bot.drift_deg = steer_deg
        if side:
            self.bot.strafe(amount)
        else:
            self.bot.walk(amount)

    def turn(self, amount):
        self.bot.turn(amount, comp=False)


@contextmanager
def world_driver(gait, bias, floor, seed, driver, jitter_rng):
    if driver == 'fast':
        sim = make_sim(gait, bias, place_tripod=False)
        sim.place(0, 0, floor['carpet_dir'])
        rec = Recorder(sim, jitter_rng)
        drive = Drive(sim)
        drive.run(0, 0, 0, 30)
        yield drive, rec
        return

    from utils.robot import Robot
    from .harness import make_link

    link, clock = make_link('mj', walls=None, seed=seed, gait=gait, bias=bias,
                            max_speed=20.0, randomize=False)
    link.place(0, 0, floor['carpet_dir'])
    with link._lock:
        rec = Recorder(link.sim, jitter_rng)
    bot = Robot(link, record=False, gait=gait)
    bot.odo_mode = 'fixed'
    try:
        clock.sleep(0.6)
        yield RobotDrive(bot, link), rec
    finally:
        bot.close()


def episode(args):
    seed, n_calls = args[:2]
    rep = args[2] if len(args) > 2 else None
    driver = args[3] if len(args) > 3 else 'fast'
    rng = np.random.default_rng(seed)
    gait, b, floor, robot = draw_world(rng)
    if rep is not None:            # replicate: same world and commands, different servo jitter
        jrng = np.random.default_rng(seed + 2_000_000 + rep)
        crng = np.random.default_rng(seed + 1_000_000)
    else:
        jrng = crng = rng
    with world_driver(gait, b, floor, seed, driver, jrng) as (d, rec):
        return collect_calls(d, rec, crng, seed, n_calls, gait, floor, robot, driver)


def collect_calls(d, rec, rng, seed, n_calls, gait, floor, robot, driver):
    s = rec.s
    rows = []
    for k in range(n_calls):
        mv = rng.choice(MOVES, p=P_MOVES)
        steer = 0.0
        if mv == 'walk':
            amt = 51.0
        elif mv == 'steer':
            amt, steer = 51.0, rng.uniform(-10, 45) if driver == 'robot' else rng.uniform(0, 30)
        elif mv == 'strafe':
            amt = rng.choice([-1, 1]) * rng.uniform(15, 60)
        elif mv == 'back':
            amt = -rng.uniform(20, 50)
        elif mv == 'turn':
            amt = rng.choice([-1, 1]) * rng.uniform(10, 90)
        else:
            amt = rng.uniform(100, 300)
        if driver == 'robot':
            p0, o0 = d.snapshot()
        else:
            p0, o0 = s.true_pose(), s.odo.copy()
        rec.clear()
        if mv == 'turn':
            d.turn(amt)
        elif mv == 'strafe':
            d.lin(amt, True)
        else:
            d.lin(amt, False, steer_deg=steer)
        if driver == 'robot':
            p1, o1 = d.snapshot()
        else:
            p1, o1 = s.true_pose(), s.odo.copy()
        tx, ty, tyaw = body_delta(p0, p1)
        cx, cy, cyaw = body_delta(o0, o1)              # commanded odometry, same frame convention
        rows.append(dict(ep=seed, k=k, driver=driver, gait=gait, move=mv, amt=amt, steer=steer, yaw0=float(p0[2]),
                         cx=cx, cy=cy, cyaw=cyaw, tx=tx, ty=ty, tyaw=tyaw,
                         meas=rec.features(), floor=floor, robot=robot))
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--episodes', type=int, default=240)
    ap.add_argument('--calls', type=int, default=20)
    ap.add_argument('--seed0', type=int, default=1000)
    ap.add_argument('--procs', type=int, default=1)
    ap.add_argument('--driver', choices=['robot', 'fast'], default='robot',
                    help='Robot commands through MuJoCo, or the historical fast fitting driver')
    ap.add_argument('--out', default='sim/data/nn_dataset.json')
    a = ap.parse_args()
    t0 = monotonic()
    rows = []
    with Pool(a.procs) as pool:
        for i, r in enumerate(pool.imap_unordered(episode, [(a.seed0 + i, a.calls, None, a.driver) for i in range(a.episodes)])):
            rows += r
            if (i + 1) % 10 == 0:
                print(f'{i + 1}/{a.episodes} episodes, {len(rows)} calls, {monotonic() - t0:.0f} s', flush=True)
                json.dump(rows, open(a.out, 'w'))
    json.dump(rows, open(a.out, 'w'))
    print('done', len(rows), 'calls', f'{monotonic() - t0:.0f} s')


if __name__ == '__main__':
    main()
