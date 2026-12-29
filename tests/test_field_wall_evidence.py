"""Geometric witnesses used after ambiguous startup or turn measurements."""
import math
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from x9_loop import LoopFollower


@pytest.mark.parametrize('second_center,accepted', [(40.4, True), (59.2, False), (None, False)])
def test_start_heading_needs_a_repeatable_center(second_center, accepted):
    f = LoopFollower.__new__(LoopFollower)
    f.a = SimpleNamespace(gap=40, gap_tol=10)
    f.bot = SimpleNamespace(last_ap=(False, True), wall_angle=lambda **kw: None,
                            probe=Mock(return_value=dict(contact=True, gap=52.0)))
    f.tracking_side = Mock(return_value=dict(contact=True, gap=41.2))
    f.side = Mock(return_value=dict(contact=second_center is not None, gap=second_center))
    f._point, f.log = Mock(), Mock()
    line = f.start_wall_angle()
    if accepted:
        expected = math.degrees(math.atan((40.8-52)/60))
        assert line['deg'] == pytest.approx(expected)
        f._point.assert_called_once_with(-60, 52., 'P')
    else:
        assert line is None
        f._point.assert_not_called()


@pytest.mark.parametrize('front_error,center,accepted', [(22, 59.5, True), (55, 59.5, False),
                                                        (22, 80, False), (22, None, False)])
def test_still_oblique_retry_uses_both_front_and_middle_contact(front_error, center, accepted):
    f = LoopFollower.__new__(LoopFollower)
    f.bot = SimpleNamespace(last_ap_gaps=(53., 66.), probe=Mock(return_value=dict(
        contact=center is not None, gap=center)))
    f._trial_line = Mock(return_value=(-92., front_error))
    f._point, f.log = Mock(), Mock()
    measured = f.measure_retry_face(dict(deg=-6.5), ('confirmed front',))
    assert (measured is not None) == accepted
    assert f._point.called == accepted


def test_retry_recenters_on_receding_ap_then_checks_the_new_measurement():
    f = LoopFollower.__new__(LoopFollower)
    f.toe_contacts = True
    f._turn_retries = 1
    f.a = SimpleNamespace(gap=40, gap_tol=10)
    f.walls = [{'pts': []}]
    f.bot = SimpleNamespace(yaw=lambda: -96., turn=Mock(), last_ap_gaps=(88.4, 77.6),
                            wall_angle=Mock(side_effect=[
                                dict(gap_a=82.2, gap_p=71.2, deg=5.2),
                                dict(gap_a=66.4, gap_p=64.4, deg=1.)]),
                            probe=Mock(return_value=dict(contact=True, gap=65.4)))
    f.log, f._point, f.strafe = Mock(), Mock(), Mock(return_value=12.)
    wall = f.stepped_turn(0., first=0.)
    assert wall['gap'] == pytest.approx(65.4)
    f.strafe.assert_called_once_with(pytest.approx(47.6))
    f.bot.turn.assert_not_called()
    f.bot.probe.assert_called_once_with('L')
