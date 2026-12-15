"""Dec 14 lap 6: at C->D a parallel A/P (-91.3 deg) was vetoed because L read ~23 mm deeper (a notch in the
wall), the stepped turn overturned and lost the wall. Fake robot with that wall: the turn must end on it.
Also a shallow corner (45 deg): there the L check still vetoes (A and P may sit on two walls).
    python3 -m tests.test_dec14_turn"""
import x9_loop as X


class Bot:
    def __init__(self, corner, notch):
        self.y, self.corner, self.notch = 0.0, corner, notch

    def turn(self, d):
        self.y += d

    def yaw(self):
        return self.y

    def wall_angle(self, _):
        t, c = self.y, self.corner
        if t > c + 11 or t < c - 12:                 # A/P miss before the corner and after overturning
            return None
        return dict(deg=c - t, gap_a=36.0, gap_p=36.0 + 2.1 * (c - t))

    def probe(self, side):
        t, c = self.y, self.corner
        off = self.notch if c - 4 <= t <= c + 6 else -13.0
        return dict(contact=1, gap=37.0 + off)


class Fake:
    def __init__(self, corner, notch):
        self.bot, self.cur, self.ev = Bot(corner, notch), {'pts': []}, []

    def log(self, **k):
        self.ev.append(k)

    def _point(self, *a):
        pass


def run(corner, notch):
    f = Fake(corner, notch)
    r = X.LoopFollower.stepped_turn(f, 0.0, -28.0)
    return f, r


def main():
    f, r = run(-91.3, 23.0)
    assert r is not None and abs(f.bot.y + r['deg'] - (-91.3)) < 1.5, (r, f.ev)
    assert any(e['ev'] == 'turn_accept_l_disagree' for e in f.ev)
    print('90 deg corner, notch under L: accepted at', round(f.bot.y + r['deg'], 1))
    f, r = run(-91.3, 0.0)
    assert r is not None and not any(e['ev'] == 'turn_accept_l_disagree' for e in f.ev)
    print('90 deg corner, no notch: normal accept')
    f, r = run(-45.0, 23.0)
    assert not any(e['ev'] == 'turn_accept_l_disagree' for e in f.ev)
    print('45 deg corner, notch under L: still vetoed (settle searches), result', r)
    print('OK')


if __name__ == '__main__':
    main()
