from types import SimpleNamespace
from unittest.mock import Mock

import pytest

import x9_loop
from x9_loop import LoopFollower


@pytest.mark.parametrize("line,valid", [(None, False), ({"deg": 21, "gap": 78}, False),
                                         ({"deg": 2, "gap": 78}, True)])
def test_last_convex_probe_requires_a_measured_outgoing_face(monkeypatch, line, valid):
    monkeypatch.setattr(x9_loop, "CONVEX_AP_TRIES", 0)
    follower = LoopFollower.__new__(LoopFollower)
    follower.toe_contacts = True
    follower.bot = SimpleNamespace(yaw=lambda: 90.0,
                                   probe=Mock(return_value={"contact": True, "gap": 78.8}))
    follower.log = Mock()
    follower.sample_side_line = Mock(return_value=line)
    result = follower.convex_settle(0)
    assert result == (line if valid else None)
    follower.sample_side_line.assert_called_once_with()


@pytest.mark.parametrize("estimate,reason", [(None, "wall_unconfirmed"),
                                             ({"deg": 0, "gap": 78.8}, "wall_points_missing")])
def test_empty_or_unconfirmed_outgoing_face_rolls_back_without_committing(estimate, reason):
    follower = LoopFollower.__new__(LoopFollower)
    original = {"yaw": 0., "pts": [(0., 100., "L")]}
    follower.walls = [original]
    follower.corners, follower.pending = [], []
    follower._n_walls = [1.]
    follower._wid, follower.new_wall = 0, False
    follower.ekf = SimpleNamespace(sig_n=2., n=8.)
    follower._apy = []
    follower._straight_chain = Mock()
    follower.log = Mock()
    follower.mark()
    follower.wall_yaw = None
    follower.convex_settle = Mock(return_value=estimate)
    assert not follower.settle("convex", 0.)
    assert follower._mark is None and follower._wid == 0
    assert follower._n_walls == [1.] and follower.wall_yaw == 0.
    assert follower.walls == [{"yaw": 0., "pts": [(0., 100., "L")]}]
    assert not follower.corners
    follower.log.assert_called_once_with(ev="lap_stop", reason=reason, kind="convex")


def test_oblique_partial_faces_need_two_separated_matching_directions():
    f = LoopFollower.__new__(LoopFollower)
    f.toe_contacts = True
    f.bot = SimpleNamespace(yaw=lambda: 90., last_ap=(True, False),
                            last_ap_gaps=(32., None), wall_angle=Mock(return_value=None),
                            probe=Mock(return_value={'contact': True, 'gap': 72.}))
    f.pending = []
    f.log = Mock()
    f.walk_watching = Mock(return_value=(50., None))
    line = {'deg': 1., 'gap': 40.}
    f.scan_convex_line = Mock(return_value=line)
    assert f.convex_settle(0.) is line
    f.walk_watching.assert_called_once()
    f.scan_convex_line.assert_called_once()
    assert f.scan_convex_line.call_args.args[1] == pytest.approx(-33.69, abs=.1)


def test_endpoint_bracket_requires_repeatable_rear_and_no_forward_contact_before_motion():
    f = LoopFollower.__new__(LoopFollower)
    f.bot = SimpleNamespace(probe=Mock(side_effect=[
        {'contact': True, 'gap': 37.}, {'contact': False}, {'contact': False},
        {'contact': True, 'gap': 40.}]))
    f.walk, f.log = Mock(), Mock()
    assert f.bracket_missing_end(stationary=True) == pytest.approx(30.)
    assert [c.args[0] for c in f.bot.probe.call_args_list] == ['P', 'A', 'L', 'P']
    f.walk.assert_not_called()
