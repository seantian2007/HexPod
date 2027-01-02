"""Forward walk decisions at the B-start home course's E-to-F corner."""
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

import exp_follow
import x8_follow as x8
from utils.contact_geometry import TOE_L1
from x9_loop import LoopFollower


def stroke(side, extension=None):
    if extension is None:
        return dict(side=side, contact=False, contact_point=None, ext=x8.FRONT_MAX)
    ahead = min(extension, x8.G_FWD) if side == 'G' else extension
    y = TOE_L1[1] + (extension - ahead) if side == 'G' else -TOE_L1[1]
    return dict(side=side, contact=True, ext=extension,
                contact_point=(TOE_L1[0] + ahead, y, -60))


def follower(*strokes):
    replies = iter(strokes)
    obj = LoopFollower.__new__(LoopFollower)
    obj.a = SimpleNamespace(right_probe=True, front_probe='G', ctrl='ekf',
                            step=50, corners=0, max_steps=4, side_every=2, gap=40)
    obj.toe_contacts = True
    obj.bot = SimpleNamespace(yaw=lambda: 0)
    obj.pose = [0, 0]
    obj._wid = 0
    obj.k = 0
    obj.pending, obj.corners = [], []
    obj.actions = []
    obj.log = Mock()

    def probe(side, **options):
        result = next(replies)
        assert side == result['side']
        obj.actions.append((side, options['max_mm']))
        return result

    def walk(distance):
        obj.actions.append(('walk', distance))
        return distance

    obj.bot.probe, obj.walk = probe, walk
    return obj


def test_isolated_right_contact_withholds_both_turn_and_walk_for_this_pass():
    # Recorded E-to-F prefix, with three additional clear witness strokes.
    f = follower(stroke('G'), stroke('H', 36.4), stroke('H'), stroke('H'),
                 stroke('H'), stroke('F'), stroke('H'))
    f.closed = f.need_align = False
    f.a.max_steps = 1
    f.new_wall_record = f.observe_wall_drift = Mock()
    f.battery_low = f.no_progress = lambda: False
    f.concave = Mock(return_value=False)
    f.ekf_step = Mock(side_effect=AssertionError('advanced after a blocked front'))
    f.run()
    assert f.actions == [('G', x8.G_MAX), ('H', 80), ('H', 51.4), ('H', 80),
                         ('H', 80), ('F', 80), ('H', 80)]
    f.concave.assert_not_called()
    assert f.pending == []
    f.ekf_step.assert_not_called()


def test_alternate_height_can_confirm_a_real_right_only_obstacle():
    checked = dict(stroke('H', 64.0), probe_frame=123456)
    f = follower(stroke('G'), stroke('H', 66.0), stroke('H'), stroke('H'), checked)
    guarded = f.front()
    assert guarded['guard_only']
    assert f.review_front_guard(guarded) is checked
    assert f.pending[-1][3]['probe_frame'] == 123456


def test_independent_but_unlocalized_obstruction_enables_only_side_line_search():
    f = follower(stroke('G'), stroke('H', 66.0), stroke('H'), stroke('H'),
                 stroke('H'), stroke('F', 20))
    guarded = f.front()
    assert f.review_front_guard(guarded) is guarded
    assert not f.pending


def test_cleared_guard_caps_forward_motion_and_remembers_the_same_corridor():
    f = follower(stroke('G'), stroke('H', 36.4), stroke('H'), stroke('H'),
                 stroke('H'), stroke('F'), stroke('H'),
                 stroke('G'), stroke('H', 28), stroke('H'), stroke('H'), stroke('H'))
    assert f.review_front_guard(f.front()) is None
    f.motion_table = None
    f.wall_yaw = 0
    f.bot.walk = lambda distance, heading: distance
    assert LoopFollower.walk(f, 50) == pytest.approx(18.2)
    second = f.front()
    assert f.review_front_guard(second) is second
    assert not f.pending


def test_partial_or_aborted_guard_stroke_never_clears_a_forward_step():
    from x9_loop import ProbeRecoveryStop
    f = follower(stroke('G'), stroke('H', 11.6), stroke('H'), stroke('H'),
                 dict(stroke('H'), by='aborted'))
    with pytest.raises(ProbeRecoveryStop, match='front_guard_incomplete'):
        f.review_front_guard(f.front())
    assert not f._front_guard


def test_only_the_confirmed_front_frame_reaches_the_turn():
    repeat = dict(stroke('G', 70.8), probe_frame=98920)
    f = follower(stroke('G', 69.6), repeat, stroke('H'))
    f.closed = f.need_align = False
    f.new_wall_record = f.observe_wall_drift = Mock()
    f.battery_low = f.no_progress = lambda: False
    f.concave = Mock(return_value=False)
    f.run()
    hint = f.concave.call_args.kwargs['front_hint']
    assert hint is f.pending[-1]
    assert hint[3]['probe_frame'] == repeat['probe_frame']


@pytest.mark.parametrize('right_series', [(36.4, None, 39.2), (27.6, 35.6), (12, 60, 58)])
def test_consistent_pair_confirms_the_right_toe(right_series):
    # The second case is the successful run's E-to-F probe pair.
    f = follower(stroke('G'), *(stroke('H', ext) for ext in right_series))
    hit = f.front()
    assert hit['side'] == 'H' and not hit.get('guard_only')
    assert f.pending[0][3]['contact_point'] == stroke('H', right_series[-1])['contact_point']
    assert len(f.pending) == 1


def test_right_front_preempts_left_sweep_even_during_a_turn():
    f = follower(stroke('G', 98), stroke('G', 100), stroke('H', 31), stroke('H', 34))
    f._mark, f._ignore_left = object(), True
    hit = f.front()
    assert hit['side'] == 'H' and not hit.get('left')
    assert [point[3]['side'] for point in f.pending] == ['H']


def test_only_supported_toe_is_mapped_when_the_other_toe_is_closer():
    f = follower(stroke('G', 56), stroke('G', 57), stroke('H', 28), stroke('H'), stroke('H'))
    hit = f.front()
    assert hit['guard_only'] and f.front_distance(hit) == pytest.approx(28)
    assert [point[3]['side'] for point in f.pending] == ['G']


def test_nested_walk_checks_both_feet_before_each_piece_of_one_command():
    f = follower(stroke('G'), stroke('H'), stroke('G'), stroke('H', 34), stroke('H', 33))
    f._mark = object()
    walked, gap = f.walk_watching(100)
    assert (walked, gap) == pytest.approx((50, 33))
    assert [side for side, _ in f.actions] == ['G', 'H', 'walk', 'G', 'H', 'H']


@pytest.mark.parametrize('face_search', [False, True])
def test_uncertain_front_contact_blocks_nested_advance_without_adding_a_wall(face_search):
    f = follower(stroke('G'), stroke('H', 36.4), stroke('H'), stroke('H'))
    f._face_search = face_search
    assert f.walk_watching(100) == pytest.approx((0, 36.4))
    assert all(action != 'walk' for action, _ in f.actions)
    assert f.pending == []


@pytest.mark.parametrize('ctrl', ['ekf', 'direct'])
def test_strafe_invalidates_front_check_before_the_steered_step(ctrl):
    f = follower(stroke('G'), stroke('H'), stroke('G'), stroke('H', 33), stroke('H', 30))
    assert not f.front()['contact']
    f.k = 1
    f.wall_yaw = 0
    f.new_wall = False
    f.measured_gap = 40
    f.ekf = x8.GapEKF(40)
    f.motion_table = None
    f.bot.strafe = lambda distance, heading: distance
    f.strafe(25)
    assert f.front_check_needed
    step = x8.Follower.ekf_step if ctrl == 'ekf' else x8.Follower.direct_step
    assert step(f) is False
    assert all(action != 'walk' for action, _ in f.actions)
    assert f.front()['side'] == 'H'
    assert not f.front_check_needed


def test_formal_hardware_enables_both_front_feet_by_default():
    with patch('sys.argv', ['exp4_formal.py']), patch.object(exp_follow, 'open_link', return_value=object()), \
            patch.object(exp_follow, 'RunLog', side_effect=StopIteration) as run_log:
        with pytest.raises(StopIteration):
            exp_follow.run_lap('exp4_formal', 'test', True)
        assert run_log.call_args.args[2].right_probe is True
    with patch('sys.argv', ['exp4_formal.py', '--no-right-probe']):
        assert exp_follow.parse('test', True).right_probe is False
    f = follower(stroke('G'))
    f.a.right_probe = False
    assert not f.front()['contact']
    assert [side for side, _ in f.actions] == ['G']


def test_formal_step_cannot_exceed_front_check_distance():
    with patch('sys.argv', ['exp4_formal.py', '--step', '100']):
        with pytest.raises(SystemExit):
            exp_follow.parse('test', True)


def test_kinematic_link_detects_wall_in_front_of_the_right_toe_only(monkeypatch):
    from sim import kin_link

    link = kin_link.SimLink.__new__(kin_link.SimLink)
    link.X = link.Y = link.yaw = 0.0
    link.probe_model = 'toe'
    x = TOE_L1[0] + 32
    link.w = SimpleNamespace(walls=[((x, -180), (x, -100))], heights={},
                             rng=SimpleNamespace(gauss=lambda *_: 0, random=lambda: 1))
    lines = []
    link._log = lines.append
    monkeypatch.setattr(kin_link.time, 'sleep', lambda _: None)
    link._probe('G', 135, 75, lift_mm=30)
    link._probe('H', 80, None, lift_mm=30)
    assert 'side=G contact=0' in lines[1]
    assert 'side=H contact=1 ext=32.0' in lines[3]
    assert f'y={-TOE_L1[1]:.1f}' in lines[3]


def test_confirmed_left_guides_geometry_while_closer_uncertain_right_limits_clearance():
    repeat = dict(stroke('G', 57), probe_frame=1007)
    f = follower(stroke('G', 56), repeat, stroke('H', 28), stroke('H'), stroke('H'))
    f.closed = f.need_align = False
    f.new_wall_record = f.observe_wall_drift = Mock()
    f.battery_low = f.no_progress = lambda: False
    f.concave = Mock(return_value=False)
    f.run()
    f.concave.assert_called_once_with(28, front_hint=f.pending[-1])
    assert f.pending[-1][3]['side'] == 'G'


@pytest.mark.parametrize("past,walked,strokes,expected_gap", [
    (91.2, 196, [stroke('G'), stroke('H', 72.8), stroke('H'), stroke('H')], 72.8),
    (76.0, 194, [stroke('G'), stroke('H', 33.6), stroke('H'), stroke('H', 62.8)], 33.6),
])
def test_repeated_right_obstruction_preempts_left_turn_after_sweep(past, walked, strokes, expected_gap):
    # Natural end-clear events of the two F-start experiments. Both sweeps
    # found a point. Neither right-front range was repeatable enough to map.
    f = follower(*strokes)
    f._turn_retries, f._end_confirmed = 2, True
    f.wall_yaw, f.prev_gap, f.a.clear_short = 0, 40, 0
    f.find_end = lambda: past
    f._end_point = (-past, 300.0, -40.0)
    f.concave = Mock(return_value=True)
    f.mark = Mock(side_effect=AssertionError("would have committed to an unverified left turn"))

    def stop_at_obstacle(_):
        guard = f.front()
        assert guard['guard_only']
        return walked, f.front_distance(guard)
    f.walk_watching = stop_at_obstacle

    assert f.convex()
    f.concave.assert_called_once_with(pytest.approx(expected_gap))
    assert f._right_block == pytest.approx((TOE_L1[0] + expected_gap, -TOE_L1[1]))
    assert f.pending == []


def test_side_probe_target_is_a_stance_not_a_wall_angle():
    f = follower()
    service = Mock(side_effect=lambda side: {'contact': True, 'gap': 40.0})
    yaw = [0.0]
    f.bot.yaw = lambda: yaw[0]
    f.bot.turn = lambda deg: yaw.__setitem__(0, yaw[0] + deg)
    f.bot.probe = service
    f.a.gap_tol = 10
    f.walls, f._apy = [dict(pts=[])], []
    # First E run's right toe: the left middle toe can face this point
    # around -113 degrees. The side measurement determines the actual wall.
    hit = (302.7, -130.2)
    f.sample_side_line = Mock(return_value={'deg': -8.0, 'gap': 60.0})
    reading = f.acquire_right_front_face(0, hit)
    assert reading['deg'] == -8.0
    assert -114 < yaw[0] < -113
    assert -123 < yaw[0] + reading['deg'] < -121
    service.assert_called_once_with('L')


def test_stalled_command_abandons_turn_and_near_target_is_successful():
    f = follower()
    yaw = [0.0]
    f.bot.yaw = lambda: yaw[0]
    f.bot.turn = Mock()
    assert not f.aim_left_probe(-110.0)
    f.bot.turn.assert_called_once()
    f.bot.turn.side_effect = lambda deg: yaw.__setitem__(0, yaw[0] + deg * 0.48)
    assert f.aim_left_probe(-5.0)


def test_repeat_side_line_replaces_incompatible_front_point():
    f = follower()
    yaw = [0.]
    f.bot.yaw = lambda: yaw[0]
    f.bot.turn = lambda angle: yaw.__setitem__(0, yaw[0] + angle)
    f.bot.probe = lambda side: dict(contact=True, gap=40.)
    f.a.gap_tol = 10
    f.walls, f._apy = [dict(pts=[])], []
    # A clean A/P/L side line at two consecutive measurements. The turn has
    # displaced the body enough that the stored front point projects too far.
    point = (302.7, -130.2)
    f.pending = [(*point, 'F', {'probe_frame': 1})]
    f.sample_side_line = Mock(side_effect=[{'deg': 3., 'gap': 10.}, {'deg': 1., 'gap': 11.}])
    reading = f.acquire_right_front_face(0, point)
    assert reading == {'deg': 1., 'gap': 11.}
    assert not f.pending
    assert f.log.call_args.kwargs['ev'] == 'right_to_side_repeat'



def test_pair_of_straight_confirmed_fronts_gives_a_search_heading():
    f = follower(stroke('G', 58), stroke('G', 60), stroke('H', 46), stroke('H', 48))
    f.bot.yaw = lambda: 35.
    f.front()
    assert -59 < f._front_chord < -57
    assert len(f.pending) == 1 and f.pending[0][3]['side'] == 'H'


def test_unconfirmed_right_toe_cannot_supply_a_two_toe_heading():
    f = follower(stroke('G', 58), stroke('G', 60), stroke('H', 48), stroke('H'), stroke('H'))
    f.front()
    assert f._front_chord is None
