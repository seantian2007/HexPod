"""A reachable wall outside the target band can justify one guarded EKF step."""
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

from x8_follow import Follower
from x9_loop import LoopFollower, ProbeRecoveryStop


def follower(responses):
    bot = SimpleNamespace(probe_model='toe', probe=Mock(side_effect=responses), wall_angle=Mock(),
                          link=SimpleNamespace(frame={}), yaw=lambda: 0.)
    args = SimpleNamespace(gap_model='sim', gait='ripple', ctrl='ekf', gap=40., gap_tol=10.,
                           right_probe=True, short_probes=True, step=50., side_every=2)
    f = LoopFollower(bot, args)
    f.new_wall_record()
    f._following_step = True
    f.wall_yaw, f.need_align = 0., False
    f.log = Mock()
    return f


def hit(gap):
    return dict(contact=True, gap=gap, by='current')


def test_same_face_allows_one_bounded_step_after_front_recheck():
    f = follower([hit(60), hit(58)])
    assert f._check_standoff(59)['gap'] == 58
    assert f.side_witness_needed and f.front_check_needed
    assert f._check_standoff(58) is None
    f.k += 1
    f._right_front = Mock(return_value=dict(contact=False, by='max_reach', ext=80))
    with patch.object(Follower, 'front', return_value=dict(side='G', contact=False, by='max_reach', ext=135)):
        f.front()
    f.side = Mock(side_effect=AssertionError('side stroke after the front clearance'))
    f.ekf_start(58.)
    f.walk = Mock(return_value=19.)
    f.bot.last_walk_odo, f.bot.last_scale, f.bot.last_slope = (30., 1.), 1., None
    assert not f.ekf_step()
    f.walk.assert_called_once_with(25.)
    assert f.dist == 19. and f.side_witness_needed
    assert f._verified_side is None and f._standoff_used


@pytest.mark.parametrize('responses', [
    [dict(contact=False, gap=None, by='max_reach')],
    [hit(60), dict(contact=False, gap=None, by='max_reach')],
    [hit(72), hit(59)], [hit(66), hit(69)],
])
def test_disagreement_or_miss_never_authorizes_standoff(responses):
    f = follower(responses)
    assert f._check_standoff(59) is None
    assert f._verified_side is None and not f._standoff_used


@pytest.mark.parametrize('side,ext,reason', [('G', 90, 'max_reach'), ('G', 135, 'current')])
def test_short_or_rejected_front_reading_blocks_advance(side, ext, reason):
    f = follower([hit(60), hit(58)])
    f._check_standoff(59)
    f.walk = Mock()
    assert not f.ekf_step()
    f.k += 1
    f._right_front = Mock(return_value=dict(contact=False, by='max_reach', ext=80))
    with patch.object(Follower, 'front', return_value=dict(side=side, contact=False, ext=ext, by=reason)):
        f.front()
    with pytest.raises(ProbeRecoveryStop, match='side_standoff_unconfirmed'):
        f.ekf_step()
    f.walk.assert_not_called()


@pytest.mark.parametrize('side', ['A', 'L', 'P', 'S', 'F', 'H'])
@pytest.mark.parametrize('reason', ['aborted', ''])
def test_interrupted_stroke_never_supplies_clearance(side, reason):
    f = follower([dict(contact=False, gap=None, by=reason, ext=95)])
    with pytest.raises(ProbeRecoveryStop, match='probe_interrupted'):
        f.bot.probe(side)
    assert f.log.call_args.kwargs['side'] == side

def test_reverified_span_precedes_both_fronts_and_one_short_step():
    f = follower([])
    f.ekf_start(40.)
    f.k = 4
    f._recovered_at, f._recovered_gap, f._span_verify = 3, 40., True
    f.side_witness_needed = True
    order = []
    def observe():
        order.extend(('S', 'P', 'S'))
        return dict(gap=40.)
    f.side_span = observe
    f.walk = Mock(side_effect=lambda step: order.append(('walk', step)) or 19.)
    f.bot.last_walk_odo, f.bot.last_scale, f.bot.last_slope = (30., 0.), 1., None
    assert not f.ekf_step()
    assert order == ['S', 'P', 'S']
    f.k += 1
    def right():
        order.append('H')
        return dict(contact=False, by='max_reach', ext=80)
    def left():
        order.append('G')
        return dict(side='G', contact=False, by='max_reach', ext=135)
    f._right_front = right
    with patch.object(Follower, 'front', side_effect=left):
        f.front()
    assert not f.ekf_step()
    assert order == ['S', 'P', 'S', 'G', 'H', ('walk', 25.)]
