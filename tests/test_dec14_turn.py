"""Dec 14 lap 6: at C->D a parallel A/P (-91.3 deg) was vetoed because L read ~23 mm deeper (a notch in the
wall), the stepped turn overturned and lost the wall. Fake robot with that wall: the turn must end on it.
Also a shallow corner (45 deg): there the L check still vetoes (A and P may sit on two walls).
    python3 -m tests.test_dec14_turn"""
import x9_loop as X


class Bot:
    def __init__(self, corner, notch):
        self.y, self.corner, self.notch = 0.0, corner, notch
        self.stepped = False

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


class Bot9(Bot):
    """Lap 9 (Dec 15): near the notch the A/P reads parallel ~15 deg early (L 24 mm off); one step on, it is right."""
    def wall_angle(self, _):
        t, c = self.y, self.corner
        if not self.stepped and c + 12 <= t <= c + 20:
            return dict(deg=-2.3, gap_a=34.8, gap_p=39.6)
        return Bot.wall_angle(self, _)

    def probe(self, side):
        t, c = self.y, self.corner
        if not self.stepped and c + 12 <= t <= c + 20:
            return dict(contact=1, gap=61.6)
        return dict(contact=1, gap=37.0 + (2.1 * (c - t)) / 2)


class Bot10(Bot):
    """Lap 10 (Dec 15, ripple): after the in-place turn the new wall is out of A/P reach until the robot strafes
    ~60 mm toward it."""
    strafed = 0.0

    def wall_angle(self, _):
        if self.strafed < 60.0:
            return None
        return Bot.wall_angle(self, _)


class Fake:
    def __init__(self, corner, notch):
        self.bot, self.cur, self.ev = Bot(corner, notch), {'pts': []}, []
        self.a = type('A', (), {'step': 50.0, 'seek': 40.0})()

    def strafe(self, d):
        self.bot.strafed = getattr(self.bot, 'strafed', 0.0) + d
        return d

    def log(self, **k):
        self.ev.append(k)

    def _point(self, *a):
        pass

    def walk_watching(self, d):               # Dec 15: the step-and-measure-again
        self.bot.stepped = True
        return d, None


def run(corner, notch):
    f = Fake(corner, notch)
    r = X.LoopFollower.stepped_turn(f, 0.0, -28.0)
    return f, r


class ToeCorner(Bot):
    def __init__(self, half_turn_hits, first_wall_seen_at, late_hits):
        super().__init__(-90.0, 0.0)
        self.half_turn_hits = half_turn_hits
        self.first_wall_seen_at = first_wall_seen_at
        self.late_hits = late_hits
        self.strafed = 0.0
        self.moves = []

    def wall_angle(self, _):
        if -76.0 < self.y <= -48.0:
            self.last_ap = self.half_turn_hits
            return None
        if self.y > -76.0:
            self.last_ap = (False, False)
            return None
        if self.strafed < self.first_wall_seen_at:
            self.last_ap = self.late_hits
            return None
        return super().wall_angle(_)


def toe_corner(half_turn_hits, first_wall_seen_at, late_hits=(False, False)):
    f = Fake(-90.0, 0.0)
    f.toe_contacts = True
    f.bot = ToeCorner(half_turn_hits, first_wall_seen_at, late_hits)

    def strafe(distance):
        f.bot.moves.append((f.bot.y, distance))
        return Fake.strafe(f, distance)
    f.strafe = strafe
    return f, X.LoopFollower.stepped_turn(f, 0.0, -28.0)


def test_toe_corner_keeps_turning_before_seeking():
    for hits in ((False, True), (True, False), (False, False)):
        f, w = toe_corner(hits, first_wall_seen_at=0.0)
        assert w is not None and abs(f.bot.y + w['deg'] + 90.0) < 1.5, f.ev
        assert f.bot.moves == [], f.ev


def test_toe_corner_bounds_late_seek():
    f, w = toe_corner((False, True), first_wall_seen_at=30.0)
    assert w is not None and abs(f.bot.y + w['deg'] + 90.0) < 1.5, f.ev
    assert len(f.bot.moves) == 1 and f.bot.moves[0][0] <= -80.0, f.ev
    assert f.bot.moves[0][1] == 30.0, f.ev

    f, w = toe_corner((False, True), first_wall_seen_at=1000.0)
    assert w is None and len(f.bot.moves) == 1, f.ev

    f, w = toe_corner((False, True), first_wall_seen_at=1000.0, late_hits=(False, True))
    assert w is None and not f.bot.moves, f.ev


def test_concave_fallback_can_stop_without_blind_seek():
    f = Fake(-90.0, 0.0)
    f.bot.last_ap = (False, False)
    f.bot.last_ap_gaps = (None, None)
    f.bot.wall_angle = lambda _: None
    f.bot.probe = lambda _: dict(contact=False)
    assert X.LoopFollower.wall_angle_any(f, allow_blind_seek=False) is None
    assert not getattr(f.bot, 'strafed', 0.0)


def main():
    f, r = run(-91.3, 23.0)
    assert r is not None and abs(f.bot.y + r['deg'] - (-91.3)) < 1.5, (r, f.ev)
    assert any(e['ev'] == 'turn_confirm' for e in f.ev), f.ev
    print('90 deg corner, notch under L: accepted after a 2nd A/P at', round(f.bot.y + r['deg'], 1))
    f, r = run(-91.3, 0.0)
    assert r is not None and not any(e['ev'] == 'turn_accept_l_disagree' for e in f.ev)
    print('90 deg corner, no notch: normal accept')
    f, r = run(-45.0, 23.0)
    assert not any(e['ev'] == 'turn_accept_l_disagree' for e in f.ev)
    print('45 deg corner, notch under L: still vetoed (settle searches), result', r)
    f = Fake(-90.0, 0.0)
    f.bot = Bot9(-90.0, 0.0)
    r = X.LoopFollower.stepped_turn(f, 0.0, -28.0)
    got = f.bot.y + r['deg'] if r else None
    assert r is not None and abs(got - (-90.0)) < 2.0, (got, f.ev)
    print('lap 9: false parallel A/P near the notch rejected, corner', round(got, 1))
    f = Fake(-90.0, 0.0)
    f.bot = Bot10(-90.0, 0.0)
    r = X.LoopFollower.stepped_turn(f, 0.0, -28.0)
    got = f.bot.y + r['deg'] if r else None
    assert r is not None and abs(got - (-90.0)) < 2.0, (got, f.ev)
    assert any(e['ev'] == 'turn_seek' for e in f.ev), f.ev
    print('lap 10: wall out of A/P reach after the turn, strafed in, corner', round(got, 1))
    test_toe_corner_keeps_turning_before_seeking()
    test_toe_corner_bounds_late_seek()
    test_concave_fallback_can_stop_without_blind_seek()
    print('Toe corner: no early strafe; bounded late recovery')
    print('OK')


if __name__ == '__main__':
    main()
