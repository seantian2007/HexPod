"""Dec 15: gyro drift from A/P wall directions, and loop closure with the drift-corrected gyro heading.

Lap 7 (exp4_formal_20261215_133041): imu_yaw + A/P angle rose +1.2 deg/min on every wall, so the
corner sum at the real closing corner (11) was only -303 deg and the loop closed one corner late.
Run: python3 -m tests.test_dec15_loop
"""
import random

import x9_loop as X


class Bot:
    def __init__(self):
        self.y = 0.0
        self.frame = 0

    def yaw(self):
        return self.y

    def _frame(self):
        return {'frame': self.frame}


def follower(rate, seed=1):
    """A lap of 10 walls (truth turns below), 9 min per wall, A/P twice per wall, gyro drifting `rate`."""
    rnd = random.Random(seed)
    o = X.LoopFollower.__new__(X.LoopFollower)
    o.bot = Bot()
    o._apy, o._wid = [], 0
    o.steps = []
    o.log = lambda **kw: o.steps.append(kw)
    turns = [-45.8, -45.3, -90.0, 89.9, 90.9, -90.9, -89.8, -22.1, -64.2, -92.6, -45.8]
    true = 0.0
    t = 0.0
    corners = []
    for k in range(12):
        for j in range(3):                       # three A/P on this wall, 3 min apart
            t += 3.0
            o.bot.frame = int(t * 60 / 0.02)
            o.bot.y = true + rate * t            # the gyro reading
            deg = rnd.gauss(0, 1.5)              # A/P noise; the body is parallel
            o._apy.append((t, o._wid, o.bot.y + deg))
        if k < 11:
            o._wid += 1
            true += turns[k]
            # the corner angle the front end measured: the drift over the ~4 min corner leaks in
            corners.append(dict(n=k + 1, kind='concave' if turns[k] < 0 else 'convex',
                                corner_deg=turns[k] + rate * 4.0, x=None, y=None))
    return o, corners


def test_rate():
    for rate in (0.0, 0.7, 1.2):
        o, _ = follower(rate)
        r = o.gyro_drift()
        assert abs(r - rate) < 0.15, (rate, r)
    print('drift rate recovered for 0 / 0.7 / 1.2 deg/min')


def test_closure():
    o, corners = follower(1.2)
    # positions: corner 11 192 cm from corner 1 on a 800 cm perimeter (as lap 7), corner 10 far away
    xy = [(0, 0), (1500, 0), (3000, 0), (4000, 0), (4000, 1500), (4000, 3000), (2500, 3000), (1000, 3000),
          (0, 3000), (0, 2000), (0, 1920), (0, 1000)]       # perimeter to corner 11 ~ 8000 mm
    for c, p in zip(corners, xy):
        c['x'], c['y'] = p
    o.corners = corners[:10]
    o._wid = 10
    o.closed = False
    assert not o.loop_closed(), 'closed at corner 10 (J->A does not match A->B)'
    o.corners = corners[:11]
    o._wid = 11
    total = sum(c['corner_deg'] for c in o.corners[1:])
    assert abs(abs(total) - 360) > X.LOOP_TOL, total          # the old test alone would miss it
    assert o.loop_closed(), o.steps[-1]
    print(f'closed at corner 11: corner sum {total:+.1f}, gyro {o.steps[-1]["gyro"]:+.1f}, drift {o.steps[-1]["drift"]}')


if __name__ == '__main__':
    test_rate()
    test_closure()
    print('ok')
