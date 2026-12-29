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
