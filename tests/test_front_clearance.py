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
