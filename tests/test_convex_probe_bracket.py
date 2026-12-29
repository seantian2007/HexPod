"""Finite-wall evidence and bounded search after both end sweeps miss."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from utils.robot import PROBE_DX
from x9_loop import LoopFollower


def follower(strokes):
    obj = LoopFollower.__new__(LoopFollower)
    obj.a = SimpleNamespace(step=50, seek=25, side_every=2)
    obj.dist = 100
    readings = iter(strokes)

    def probe(side):
        expected, gap = next(readings)
        assert expected == side
        return dict(contact=gap is not None, gap=gap)

    obj.bot = SimpleNamespace(probe=probe)
    obj.walk = Mock(side_effect=abs)
    obj.strafe = Mock(side_effect=lambda across: across)
    obj.log = Mock()
    obj.pending = []
    return obj


@pytest.mark.parametrize('gap,sign', [(25, -1), (None, 1)])
def test_repeatable_rear_only_bounds_endpoint_on_either_side_of_middle_toe(gap, sign):
    obj = follower([('P', None), ('P', 30), ('A', None), ('L', gap), ('P', 32)])
    assert obj.bracket_missing_end() == sign * PROBE_DX / 2
    assert obj.dist == 100 - PROBE_DX / 2
    assert obj.pending == []


def test_seeing_three_toes_again_keeps_old_wall_and_uses_current_gap():
    obj = follower([('P', 42), ('A', 40), ('L', 41)])
    assert obj.bracket_missing_end() is None
    assert obj.last_gap == 41
    obj.walk.assert_not_called()


def test_no_evidence_retreat_is_bounded_by_explored_track_without_guessing_an_end():
    obj = follower([('P', None)] * 10)
    obj.dist = 40
    assert obj.bracket_missing_end() is None
    assert [call.args[0] for call in obj.walk.call_args_list] == [-30, -10]
    assert obj.dist == 0
    assert obj.pending == []


def test_new_middle_hit_after_a_small_inward_shift_stays_at_the_observed_pose():
    obj = follower([('A', None), ('L', None), ('L', 62)])
    obj.walk_watching = Mock()
    assert obj.find_face_beyond_end(0) == (62, None)
    obj.strafe.assert_called_once_with(25)
    obj.walk_watching.assert_not_called()
    obj.walk.assert_not_called()


def test_blocked_front_stops_entry_search_and_restores_partial_offset():
    obj = follower([('A', None), ('L', None), ('L', None)])
    obj.walk_watching = Mock(return_value=(15, 18))
    assert obj.find_face_beyond_end(0) == (None, None)
    obj.walk_watching.assert_called_once_with(PROBE_DX)
    assert [call.args[0] for call in obj.strafe.call_args_list] == [25, -25]
    obj.walk.assert_called_once_with(-15)
