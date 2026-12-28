"""Closed-loop recoil and limited-stroke regressions. No prior floor data enters the follower."""
import unittest
from types import SimpleNamespace

from utils.robot import Robot
from x9_loop import LoopFollower, ProbeRecoveryStop


class Wall:
    """Disturb the body on contact and apply only part of the requested side motion."""
    def __init__(self, gap, traction, recoil):
        self.gap = gap
        self.traction = traction
        self.recoil = recoil
        self.strokes = []
        self.moves = []

    def side(self, max_mm):
        self.strokes.append(max_mm)
        if self.gap > max_mm:
            return dict(contact=False, gap=None)
        gap = self.gap
        self.gap += self.recoil if gap > 50 else self.recoil / 4
        return dict(contact=True, gap=gap)

    def strafe(self, distance):
        self.moves.append(distance)
        self.gap -= self.traction * distance


def follower(wall):
    o = LoopFollower.__new__(LoopFollower)
    o.short_probes = True
    o.a = SimpleNamespace(gap=40., gap_tol=10.)
    o.side, o.strafe = wall.side, wall.strafe
    o.k, o._recovered_at, o._recovery_count = 1, -1, 0
    o.events = []
    o.log = lambda **kw: o.events.append(kw)
    o.ekf_start = lambda gap: None
    return o


class TestShortProbes(unittest.TestCase):
    def test_recovery_gets_an_actual_near_contact(self):
        wall = Wall(72, .80, 5)
        o = follower(wall)
        self.assertLessEqual(o.tracking_side()['gap'], 50)
        self.assertEqual(wall.strokes, [50, 95, 50, 50])
        self.assertEqual(o._recovery_count, 1)

    def test_partial_progress_renews_only_on_nearer_contact(self):
        wall = Wall(72, .55, 4)
        o = follower(wall)
        self.assertLessEqual(o.tracking_side()['gap'], 50)
        self.assertEqual(wall.strokes.count(95), 1)
        self.assertTrue(any(e['ev'] == 'side_progress' for e in o.events))

    def test_spinning_feet_stop_within_original_clearance_budget(self):
        wall = Wall(72, 0, 6)
        o = follower(wall)
        with self.assertRaisesRegex(ProbeRecoveryStop, 'short_side_contact_unconfirmed'):
            o.tracking_side()
        self.assertEqual(wall.moves, [32, 10])
        self.assertEqual(wall.strokes, [50, 95, 50, 50, 60])
        self.assertEqual(o.events[-1]['ev'], 'lap_stop')

    def test_travel_prediction_cannot_reset_repeated_recovery(self):
        wall = Wall(72, 1, 2)
        o = follower(wall)
        for k in (1, 2):
            o.k = k
            wall.gap = 72
            o.tracking_side()
        o.dist = 1000
        wall.gap = 72
        with self.assertRaisesRegex(ProbeRecoveryStop, 'repeated_side_recoil'):
            o.tracking_side()
        wall.gap = 40
        o.k = 3
        o.tracking_side()
        self.assertEqual(o._recovery_count, 0)

    def test_censored_miss_is_verified_before_wall_end(self):
        wall = Wall(120, 1, 2)
        o = follower(wall)
        self.assertFalse(o.tracking_side()['contact'])
        self.assertEqual(wall.strokes, [50, 95])
        self.assertEqual(wall.moves, [])

    def test_repeated_ap_with_no_heading_error_stops(self):
        o = follower(Wall(40, 1, 2))
        o._small_heading_checks = []
        for k in (1, 2, 9, 11):
            o.k = k
            o.check_repeated_alignment(1)
        o.k = 14
        with self.assertRaisesRegex(ProbeRecoveryStop, 'repeated_alignment'):
            o.check_repeated_alignment(-2)

    def test_tripod_opt_in_selects_its_own_table_and_toe_contact_model(self):
        from unittest.mock import patch
        import exp_follow
        from utils.motion_model import sim_table
        with patch('sys.argv', ['exp4_formal.py', '--gait', 'tripod', '--short-probes']):
            args = exp_follow.parse('test', True)
        self.assertEqual((args.gait, args.gap_model, args.probe_model), ('tripod', 'sim', 'toe'))
        self.assertNotEqual(sim_table(args.gait)['strafe_left'], sim_table('ripple')['strafe_left'])

    def test_static_ap_disagreement_does_not_trigger_more_strokes(self):
        bot = Robot.__new__(Robot)
        gaps = iter([30, 47, 43])
        seen = []
        def probe(side, *, max_mm):
            seen.append((side, max_mm))
            return dict(contact=True, gap=next(gaps))
        bot.probe = probe
        self.assertIsNone(bot.wall_angle(max_mm=55))
        self.assertEqual(seen, [('A',55), ('P',55), ('A',55)])
