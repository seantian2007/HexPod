"""Lost-middle-toe regressions from the two December 29 evening runs."""
from unittest.mock import Mock
from types import SimpleNamespace

import pytest

from x9_loop import LoopFollower, ProbeRecoveryStop


class NewObservationNeeded(Exception):
    pass


def field_setup(wall, angle, gaps, *, center=38.0, final_center=38.6, second_angle=None,
                provisional=False, first_miss=None):
    follower = LoopFollower.__new__(LoopFollower)
    follower.toe_contacts = True
    follower._turn_retries = 0
    follower._apy = []
    follower.a = SimpleNamespace(step=50., seek=40., gap=40., gap_tol=10.)
    follower.walls = [{'pts': []}]
    second_angle = angle if second_angle is None else second_angle
    second = dict(deg=second_angle, gap_a=37., gap_p=40., provisional=provisional)
    middle = iter([first_miss or dict(contact=False, gap=None, ext=95., by='max_reach'), center, final_center])

    def probe(side, **kw):
        hit = next(middle)
        if isinstance(hit, dict):
            return hit
        if hit is None:
            return dict(contact=False, gap=None, by='max_reach', ext=kw['max_mm'])
        return dict(contact=True, gap=hit, by='current', ext=hit)

    follower.bot = SimpleNamespace(
        yaw=lambda: wall, turn=Mock(side_effect=NewObservationNeeded),
        wall_angle=Mock(side_effect=[dict(deg=angle, gap_a=gaps[0], gap_p=gaps[1]),
                                    second, None]),
        probe=Mock(side_effect=probe))
    follower._point, follower.log = Mock(), Mock()
    follower.strafe = Mock(return_value=34.)
    return follower


def test_far_pair_repositions_once_then_verifies_at_original_heading():
    f = field_setup(-42.9, -1.1, (89.618, 92.018))
    line = f.stepped_turn(0., 0., front_hint=('G', 115794))
    assert line == dict(deg=-1.1, gap=38.5)
    f.strafe.assert_called_once_with(pytest.approx(59.618))
    f.bot.turn.assert_not_called()
    assert f.bot.probe.call_args_list[1].kwargs == dict(lift_mm=30., max_mm=95)
    f._point.assert_called_once_with(0., 38.6, 'L')


def test_close_pair_tests_short_lower_stroke_before_rotating_or_translating():
    f = field_setup(-15.6, -1.9, (35.218, 39.218))
    line = f.stepped_turn(0., 0., front_hint=('G', 214434))
    assert line == dict(deg=-1.9, gap=38.5)
    f.strafe.assert_not_called()
    f.bot.turn.assert_not_called()
    assert f.bot.probe.call_args_list[1].kwargs == dict(lift_mm=30., max_mm=46)


@pytest.mark.parametrize('failure', [dict(center=None), dict(final_center=None), dict(final_center=17),
                                    dict(center=19), dict(provisional=True), dict(second_angle=4.)])
def test_reacquisition_rejects_unverified_observations(failure):
    f = field_setup(-15.6, -1.9, (35.218, 39.218), **failure)
    with pytest.raises(NewObservationNeeded):
        f.stepped_turn(0., 0., front_hint=('G', 214434))
    f.strafe.assert_not_called()
    f._point.assert_not_called()


def test_guard_only_obstacle_does_not_enable_shallow_face_search():
    f = field_setup(-15.6, -1.9, (35.218, 39.218))
    with pytest.raises(NewObservationNeeded):
        f.stepped_turn(0., 0., front_hint=None)
    assert len(f.bot.probe.call_args_list) == 1
    f._point.assert_not_called()


@pytest.mark.parametrize('first_miss', [dict(by='aborted', ext=95.), dict(by='max_reach', ext=60.),
                                          dict(by='unknown', ext=95.)])
def test_incomplete_empty_stroke_cannot_authorize_lateral_motion(first_miss):
    f = field_setup(-42.9, -1.1, (89.618, 92.018),
                    first_miss=dict(contact=False, gap=None, **first_miss))
    with pytest.raises(ProbeRecoveryStop, match='turn_probe_incomplete'):
        f.stepped_turn(0., 0., front_hint=('G', 115794))
    f.strafe.assert_not_called()
    f.bot.turn.assert_not_called()
    f._point.assert_not_called()


def test_partial_stroke_discards_only_the_provisional_wall_before_logging_stop():
    from exp_follow import ExpFollower

    f = ExpFollower.__new__(ExpFollower)
    f.walls = [{'pts': ['kept', 'tentative'], 'yaw': -20.}]
    f._mark, f._wid, f.widx = 1, 3, 3
    f._apy = [(0., 2, -20.), (1., 3, -63.)]
    f._n_walls, f._trial_slip_count = [1., 7.], 1
    f.pending, f._straight_chain = ['tentative front'], Mock()
    records = []
    f.rlog = SimpleNamespace(ctx={'wall': 3}, ev=lambda name: records.append((name, f.widx)))
    f.log = lambda ev, **fields: records.append((ev, f.widx))
    with pytest.raises(ProbeRecoveryStop, match='turn_probe_incomplete'):
        f.check_turn_probe(dict(contact=False, by='aborted', ext=95.), 95)
    assert records == [('turn_abort', 3), ('lap_stop', 2)]
    assert f._mark is None and f.cur['pts'] == ['kept'] and f.pending == []
    assert f._wid == f.widx == f.rlog.ctx['wall'] == 2
    assert f._apy == [(0., 2, -20.)] and f._n_walls == [1.]
    assert f.wall_yaw == -20.
