"""Front-to-side handoff at a medium-angle bend measured on the D wall."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from x9_loop import LoopFollower


@pytest.mark.parametrize("first_y,can_test", [(167.2, True), (156.0, False)])
def test_two_lateral_g_profiles_request_verification_only_when_repeatable(first_y, can_test):
    # Fields from the confirmed G bursts at pass 22 on 2026-12-29 21:31.
    # The second case introduces a 14 mm discrepancy within the G repeat tolerance.
    points = iter([
        ('G', 112.0, (300.5, first_y)), ('G', 114.8, (300.5, 170.0)),
        ('H', 80.0, None),
        ('G', 119.2, (270.5, 204.4)), ('G', 118.4, (270.5, 203.6)),
        ('F', 80.0, None),
    ])

    def probe(side, **options):
        expected, ext, xy = next(points)
        assert side == expected
        return dict(side=side, contact=xy is not None, ext=ext,
                    contact_point=(*xy, -59.5) if xy else None)

    follower = LoopFollower.__new__(LoopFollower)
    follower.toe_contacts = True
    follower._turn_retries = 0
    follower.a = SimpleNamespace(front_probe='G', right_probe=True)
    follower.bot = SimpleNamespace(probe=probe, yaw=lambda: 0.0)
    follower.pose = (0., 0.)
    follower.corners, follower.pending = [], []
    follower.wall_yaw = 0.
    follower.log = Mock()
    follower.try_shallow = Mock(return_value=True)
    first = follower.front()
    assert first['left']
    assert follower.shallow(first)
    assert follower.try_shallow.called is can_test
    if can_test:
        args, kwargs = follower.try_shallow.call_args
        assert args[1] == pytest.approx(-48.24, abs=.05)
        assert [p[2] for p in args[3]] == ['G', 'G']
        assert kwargs == dict(require_repeat=True)
    assert not follower.corners
    assert follower._ignore_left


def test_empty_scan_at_limit_skips_indistinguishable_heading():
    # 22:21 field run, pass 33: both offset strokes were empty at -152.7 deg.
    follower = LoopFollower.__new__(LoopFollower)
    follower.toe_contacts = True
    follower.a = SimpleNamespace(seek=30.)
    follower.walls = [{'pts': []}]
    follower.log = Mock()
    follower.bot = SimpleNamespace(yaw=lambda: -152.7, turn=Mock(), last_ap=(False, False),
                                   wall_angle=Mock(return_value=None))
    follower.strafe = Mock(return_value=18.)
    assert follower.stepped_turn(0., 0., max_turn=155.) is None
    follower.bot.turn.assert_not_called()
    follower.log.assert_any_call(ev='turn_limit_sampled', turned=-152.7, remaining=-2.3)
