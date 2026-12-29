"""Shallow-side confirmation after the center toe misses a full stroke."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from utils.robot import Robot
from x9_loop import LoopFollower, ProbeRecoveryStop


# Two separately confirmed G profiles, saved by the robot in the map frame.
HINTS = [(377.8, -752.7), (398.6, -726.4)]
PRE_TURN = [('A', 54.018), ('P', 32.018), ('A', 59.218), ('P', 37.218), ('L', None)]


def setup_trial(observations):
    f = LoopFollower.__new__(LoopFollower)
    f.short_probes = f.toe_contacts = True
    f.a = SimpleNamespace(gap=40., gap_tol=10., right_probe=True)
    f.walls = [{'pts': []}]
    f._apy = []
    f.pose = [193.8, -489.9]
    yaw = [-126.4]
    f.bot = SimpleNamespace(probe_model='toe', yaw=lambda: yaw[0])
    f.bot.turn = Mock(side_effect=lambda turn: yaw.__setitem__(0, yaw[0] + turn))
    f.log = Mock()
    f._point = Mock()
    f.walk = Mock()
    f.walk_watching = Mock(side_effect=lambda d: (d, None))
    observations = iter(observations)

    def probe(side, **kw):
        expected, gap = next(observations)
        assert expected == side
        if isinstance(gap, dict):
            return gap
        return dict(contact=gap is not None, gap=gap, ext=kw.get('max_mm', 95.) if gap is None else gap,
                    by='current' if gap is not None else 'max_reach')
    f.bot.probe = Mock(side_effect=probe)
    f.bot.wall_angle = lambda *args, **kw: Robot.wall_angle(f.bot, *args, **kw)
    return f


def test_recovers_from_recorded_pair_only_with_two_new_station_confirmations():
    f = setup_trial(PRE_TURN + [('A', 39.), ('P', 39.), ('L', 40.)] * 2)
    walked, front, wall, _ = f.early_shallow_line(-128.37, HINTS, -95.17)
    assert wall == {'deg': 0., 'gap': 39.}
    assert front is None and walked == 90.
    assert f.bot.turn.call_args_list[0].args[0] == pytest.approx(10.39, abs=.1)
    assert [c.args for c in f.walk_watching.call_args_list] == [(60.,), (30.,)]
    assert all(c.kwargs['max_mm'] == 52 for c in f.bot.probe.call_args_list[len(PRE_TURN):])


@pytest.mark.parametrize('middle', [None, 2., 22.])
def test_reoriented_miss_too_close_or_noncollinear_refuses_forward(middle):
    f = setup_trial(PRE_TURN + [('A', 39.), ('P', 39.), ('L', middle)])
    walked, _, wall, may_search = f.early_shallow_line(-128.37, HINTS, -95.17)
    assert walked == 60. and wall is None and not may_search
    f.walk_watching.assert_called_once_with(60.)
    assert f.bot.yaw() == pytest.approx(-126.4)


def test_failed_second_station_undoes_only_the_verification_advance():
    f = setup_trial(PRE_TURN + [('A', 39.), ('P', 39.), ('L', 40.)] +
                    [('A', 40.), ('P', 40.), ('L', None)])
    walked, _, wall, may_search = f.early_shallow_line(-128.37, HINTS, -95.17)
    assert walked == 60. and wall is None and not may_search
    f.walk.assert_called_once_with(-30.)
    assert f.bot.yaw() == pytest.approx(-126.4)


def test_provisional_side_pair_cannot_form_a_verified_wall():
    f = setup_trial([('A', 54.), ('P', 32.), ('A', None), ('P', 37.), ('L', 43.)])
    assert f.probe_side_triplet() == (None, None)
    f._point.assert_not_called()


def test_same_probes_incompatible_with_front_points_do_not_steer():
    f = setup_trial(PRE_TURN)
    _, _, wall, _ = f.early_shallow_line(-128.37, [(x + 100, y) for x, y in HINTS], -95.17)
    assert wall is None
    f.bot.turn.assert_not_called()


@pytest.mark.parametrize('reading', [
    dict(contact=False, gap=None, by='max_reach', ext=60.),
    dict(contact=False, gap=None, by='aborted', ext=95.),
    dict(contact=True, gap=42., by='aborted', ext=42.),
])
def test_partial_or_aborted_center_never_authorizes_the_alignment(reading):
    f = setup_trial(PRE_TURN[:-1] + [('L', reading)])
    with pytest.raises(ProbeRecoveryStop, match='turn_probe_incomplete'):
        f.early_shallow_line(-128.37, HINTS, -95.17)
    f.bot.turn.assert_not_called()
    f.walk_watching.assert_called_once_with(60.)


def wrapped_probe(reading):
    bot = SimpleNamespace(probe_model='toe', link=SimpleNamespace(frame={}), yaw=lambda: 0.)
    raw_probe = Mock(return_value=reading)
    bot.probe = raw_probe
    bot.wall_angle = lambda *args, **kwargs: Robot.wall_angle(bot, *args, **kwargs)
    follower = LoopFollower(bot, SimpleNamespace())
    follower.log = Mock()
    return follower, raw_probe


def test_partial_anterior_stroke_stops_before_requesting_posterior_stroke():
    f, raw_probe = wrapped_probe(dict(contact=False, gap=None, by='max_reach', ext=35.))
    with pytest.raises(ProbeRecoveryStop, match='turn_probe_incomplete'):
        f.bot.wall_angle(max_mm=52)
    assert raw_probe.call_count == 1
    assert raw_probe.call_args.args[0] == 'A'
    f.log.assert_called_once_with(ev='lap_stop', reason='turn_probe_incomplete', side='A',
                                  outcome='max_reach', requested_mm=52, reported_mm=35.)


def test_operator_abort_during_heading_check_preserves_current_wall_and_its_index():
    f, _ = wrapped_probe(dict(contact=True, gap=42., by='aborted', ext=42.))
    f._wid = 0
    f.wall_yaw = -20.
    f.walls = [{'pts': ['keep'], 'yaw': -20.}]
    committed_reading = (0., 0, -20.)
    f._apy = [committed_reading]
    f.cancel_turn = Mock()

    def bad_heading():
        f.cur['pts'].append('tentative')
        f._apy.append((1., 0, -99.))
        f.bot.probe('G')

    f.wall_angle_any = bad_heading
    with pytest.raises(ProbeRecoveryStop, match='turn_probe_incomplete'):
        f.heading_align()
    assert f._mark is None and f._wid == 0 and f.wall_yaw == -20.
    assert f.cur['pts'] == ['keep'] and f._apy == [committed_reading]
    f.cancel_turn.assert_not_called()
