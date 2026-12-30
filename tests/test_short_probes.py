"""Closed-loop recoil and limited-stroke regressions. No prior floor data enters the follower."""
import unittest
from types import SimpleNamespace

from utils.motion_model import sim_table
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
        return self.predicted_ratio * distance


def follower(wall):
    o = LoopFollower.__new__(LoopFollower)
    o.short_probes = True
    o.motion_table = sim_table('ripple')
    o.a = SimpleNamespace(gap=40., gap_tol=10.)
    wall.predicted_ratio = o.motion_table['strafe_left']['ratio']
    o.side, o.strafe = wall.side, wall.strafe
    o.k, o._recovered_at, o._recovery_count = 1, -1, 0
    o.events = []
    o.log = lambda **kw: o.events.append(kw)
    o.ekf_start = lambda gap: None
    return o


class TestShortProbes(unittest.TestCase):
    def test_formal_default_and_explicit_comparisons(self):
        import exp_follow
        from unittest.mock import patch
        for formal, options, expected in [
                (True, [], True), (True, ['--no-short-probes'], False),
                (True, ['--legacy-probes'], False), (True, ['--front-end', 'direct'], False),
                (True, ['--gap', '65'], False), (False, [], False)]:
            with self.subTest(formal=formal, options=options), patch('sys.argv', ['trial', *options]):
                self.assertEqual(exp_follow.parse('test', formal).short_probes, expected)

    def test_recovery_gets_an_actual_near_contact(self):
        wall = Wall(72, .80, 5)
        o = follower(wall)
        self.assertLessEqual(o.tracking_side()['gap'], 50)
        self.assertEqual(wall.strokes[:2], [52, 95])
        self.assertEqual(len(wall.strokes), 3)
        self.assertEqual(len(wall.moves), 1)
        self.assertEqual(o._recovery_count, 1)

    def test_partial_progress_renews_only_on_nearer_contact(self):
        wall = Wall(72, .45, 4)
        o = follower(wall)
        self.assertLessEqual(o.tracking_side()['gap'], 50)
        self.assertEqual(wall.strokes.count(95), 1)
        moves = [e for e in o.events if e['ev'] == 'short_recovery']
        self.assertGreater(len(moves), 1)
        for previous, current in zip(moves, moves[1:]):
            self.assertAlmostEqual(previous['gap'], current['before_mm'], places=1)
            self.assertLess(current['before_mm'], previous['before_mm'] - 2)

    def test_spinning_feet_with_recoil_get_one_diagnostic_then_stop(self):
        wall = Wall(72, 0, 6)
        o = follower(wall)
        with self.assertRaisesRegex(ProbeRecoveryStop, 'short_side_contact_unconfirmed'):
            o.tracking_side()
        self.assertEqual(wall.moves, [52, 58])
        self.assertEqual(wall.strokes, [52, 95, 74, 95, 80])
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
        self.assertEqual(o.events[-1]['previous_recoveries'], 2)
        self.assertEqual(o.events[-1]['last_recovery_pass'], 2)
        self.assertEqual(o.events[-1]['gap_mm'], 72)
        wall.gap = 40
        o.k = 3
        o.tracking_side()
        self.assertEqual(o._recovery_count, 0)

    def test_censored_miss_is_verified_before_wall_end(self):
        wall = Wall(120, 1, 2)
        o = follower(wall)
        self.assertFalse(o.tracking_side()['contact'])
        self.assertEqual(wall.strokes, [52, 95])
        self.assertEqual(wall.moves, [])

    def test_field_gaps_get_gait_specific_approach_without_reprobing_settle(self):
        for gap in (52.018, 54.018, 81.218):
            with self.subTest(gap=gap):
                wall = Wall(gap, .56, 3)
                o = follower(wall)
                confirmed = wall.side(95)
                result = o._keep_side_reading(confirmed)
                first = min((gap - 35) / o.motion_table['strafe_left']['ratio'], gap - 20, 60)
                self.assertAlmostEqual(wall.moves[0], first)
                self.assertGreater(wall.moves[0], gap - 40 if gap < 60 else 40)
                self.assertLessEqual(result, 45)
                self.assertEqual(len(wall.strokes), 1 + len(wall.moves))
                self.assertLessEqual(len(wall.moves), 3)

    def test_contact_at_nominal_limit_can_confirm_then_recenter(self):
        wall = Wall(50.018, .58, 4)
        o = follower(wall)
        result = o.tracking_side()
        self.assertEqual(wall.strokes[0], 52)
        self.assertNotIn(95, wall.strokes)
        self.assertLessEqual(result['gap'], 45)
        self.assertEqual(len(wall.moves), 1)

    def test_ap_estimate_alone_cannot_authorize_inward_motion(self):
        wall = Wall(110, .6, 4)
        o = follower(wall)
        self.assertIsNone(o._keep_side_reading(dict(contact=False, gap=None), fallback=72))
        self.assertTrue(o.side_witness_needed)
        self.assertEqual(wall.strokes, [])
        self.assertFalse(o.tracking_side()['contact'])
        self.assertEqual(wall.moves, [])
        self.assertEqual(wall.strokes, [52, 95])

    def test_unreachable_face_cannot_renew_a_command(self):
        wall = Wall(65, 0, 40)
        o = follower(wall)
        with self.assertRaisesRegex(ProbeRecoveryStop, 'short_side_contact_unconfirmed'):
            o.tracking_side()
        self.assertEqual(wall.strokes, [52, 95, 67, 95])
        self.assertEqual(len(wall.moves), 1)

    def test_stall_on_two_measured_zero_gains(self):
        wall = Wall(54, 0, 0)
        o = follower(wall)
        with self.assertRaisesRegex(ProbeRecoveryStop, 'short_side_contact_unconfirmed'):
            o.tracking_side()
        self.assertEqual(len(wall.moves), 2)
        self.assertEqual(wall.strokes.count(95), 1)

    def test_after_strafe_restarts_gap_once_before_the_next_walk(self):
        from unittest.mock import Mock
        from x8_follow import Follower
        o = follower(Wall(54.018, .56, 3))
        e = o.ekf = Mock(g=52, n=0, motion_table=o.motion_table)
        e.command.return_value = e.steering_neutral.return_value = 0
        o.a.step, o.a.side_every = 50, 2
        o.k = 2
        o.bot = SimpleNamespace(last_scale=1, last_slope=None)
        o.ekf_start = Mock()
        o.walk, o.dist = lambda step: step, 0
        self.assertFalse(Follower.ekf_step(o))
        o.ekf_start.assert_called_once()
        e.innovation.assert_not_called()
        e.update.assert_not_called()
        e.predict.assert_not_called()
        self.assertTrue(o.side_witness_needed)
        o.k = 3 # The independent short check also runs on an unscheduled pass.
        self.assertFalse(Follower.ekf_step(o))
        self.assertFalse(o.side_witness_needed)
        self.assertEqual(o._recovery_count, 0)
        e.predict.assert_called_once()

    def test_evening_post_ap_middle_miss_blocks_odd_pass_forward_command(self):
        from unittest.mock import Mock
        from x8_follow import Follower
        for ap_gap in (37.8, 48.2):
            with self.subTest(ap_gap=ap_gap):
                wall = Wall(110, .6, 4)
                o = follower(wall)
                o.k, o.a.step, o.a.side_every = 19, 50, 2
                o.ekf = Mock(g=ap_gap)
                o.walk = Mock()
                o.wall_ended = Mock(return_value=True)
                o._keep_side_reading(dict(contact=False, gap=None), fallback=ap_gap)
                self.assertTrue(Follower.ekf_step(o))
                self.assertEqual(wall.strokes, [52, 95])
                o.walk.assert_not_called()
                self.assertTrue(o.side_witness_needed)
                o.wall_ended.assert_called_once()

    def test_reacquiring_old_face_requests_quiet_independent_middle_probe(self):
        from unittest.mock import Mock
        o = follower(Wall(74.4, .6, 3))
        o.k, o.a.seek, o.wall_yaw, o.dist = 18, 40, -90, 252
        o._side_seek_along = None
        o.find_end = lambda: 100
        o.strafe = Mock(side_effect=lambda mm: .58 * mm)
        o.side = Mock(side_effect=[dict(contact=True, gap=74.4), dict(contact=True, gap=35.6),
                                   dict(contact=True, gap=40.0)])
        self.assertTrue(o.convex())
        self.assertFalse(o.need_align)
        self.assertTrue(o.side_witness_needed)
        self.assertEqual(o._recovery_count, 1)
        o.k += 1
        self.assertTrue(o.tracking_side()['side_witness'])
        self.assertFalse(o.side_witness_needed)
        self.assertEqual(o._recovery_count, 0)
        self.assertEqual(o.side.call_args.kwargs['max_mm'], 52)

    def test_backstep_forward_oscillation_exhausts_net_progress_budget(self):
        from x9_loop import NO_PROGRESS_N
        o = follower(Wall(40, 1, 0))
        o.corners = []
        o.dist = 100
        self.assertFalse(o.no_progress())
        for k in range(1, NO_PROGRESS_N + 1):
            o.dist = 50 if k % 2 else 100
            self.assertEqual(o.no_progress(), k == NO_PROGRESS_N)

    def test_post_shuffle_noise_at_short_probe_limit_does_not_restart_approach(self):
        o = follower(Wall(50.8, 0, 0))
        o.side_witness_needed = True
        o.k, o._recovered_at, o._recovery_count, o._recovered_gap = 54, 53, 2, 46.8
        self.assertTrue(o.tracking_side()['side_witness'])
        self.assertEqual(o._recovery_count, 0)
        self.assertFalse(o.side_witness_needed)

    def test_witness_requires_clearance_short_stroke_and_fresh_corroboration(self):
        cases = [(4, 1, 46.8, 'side_clearance_too_small'),
                 (53, 1, 46.8, 'repeated_side_recoil'),
                 (50.8, 1, 35, 'repeated_side_recoil'),
                 (50.8, 3, 46.8, 'repeated_side_recoil')]
        for gap, passes, prior, reason in cases:
            with self.subTest(gap=gap, passes=passes, prior=prior):
                wall = Wall(gap, 0, 0)
                o = follower(wall)
                o.side_witness_needed = True
                o.k, o._recovered_at, o._recovery_count, o._recovered_gap = 53+passes, 53, 2, prior
                with self.assertRaisesRegex(ProbeRecoveryStop, reason):
                    o.tracking_side()
                self.assertFalse(wall.moves)

    def test_convex_edge_placement_requires_a_fresh_shifted_toe_and_both_fronts_clear(self):
        from unittest.mock import Mock
        miss = dict(contact=False, gap=None)
        for ahead, front, middle in ((True, None, 38.), (True, 9., None), (False, None, None),
                                     (True, None, None)):
            with self.subTest(ahead=ahead, front=front, middle=middle):
                o = follower(Wall(95., .5, 2.))
                o.a.right_probe, o.a.step, o.toe_contacts = True, 50., True
                o.dist, o.pending = 0., []
                o.bot = SimpleNamespace(probe=Mock(return_value=dict(contact=ahead, gap=65. if ahead else None)))
                o.walk_watching = Mock(return_value=(40. if front is None else 0., front))
                o.side = Mock(side_effect=[dict(miss, by='max_reach', ext=68.),
                                           dict(miss, by='max_reach', ext=95.),
                                           dict(contact=middle is not None, gap=middle)])
                o.strafe = Mock(return_value=27.)
                if middle is None:
                    with self.assertRaisesRegex(ProbeRecoveryStop, 'short_side_contact_unconfirmed'):
                        o.recover_side_contact(66., edge_ahead=True)
                else:
                    self.assertEqual(o.recover_side_contact(66., edge_ahead=True)['gap'], middle)
                    self.assertTrue(o.side_witness_needed)
                self.assertEqual(o.dist, 40. if ahead and front is None else 0.)
                if ahead:
                    o.walk_watching.assert_called_once_with(50.)
                else:
                    o.walk_watching.assert_not_called()
                o.strafe.assert_called_once()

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
