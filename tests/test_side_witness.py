from collections import deque
from types import SimpleNamespace
from unittest.mock import Mock, call

import pytest

from utils.contact_geometry import TOE_L2
from utils.side_witness import acquire_side_line, observe_known_side, IncompleteSideWitness
from x9_loop import LoopFollower, ProbeRecoveryStop


class ProbeBot:
    def __init__(self, returns):
        self.returns = list(returns)
        self.calls = []

    def yaw(self):
        return 0.

    def probe(self, side, max_mm, reach=None):
        wanted, value = self.returns.pop(0)
        assert side == wanted
        self.calls.append((side, max_mm, reach))
        if value is None:
            return dict(contact=False, ext=max_mm, by='max_reach')
        if isinstance(value, dict):
            return value
        x = {'S': 20, 'P': -60, 'A': 60, 'L': 0}[side]
        return dict(contact=True, by='reach' if side == 'S' else 'current',
                    contact_point=(x, TOE_L2[1] + value, -39.5))


def known(bot):
    return observe_known_side(bot, 0, 58, heading_tolerance=8, yaw_tolerance=3)


def starting(bot):
    return acquire_side_line(bot, 58, angle_limit=20, yaw_tolerance=3, line_tolerance=6)


def test_known_line_uses_reported_toes_and_bounds_every_stroke():
    bot = ProbeBot([('S', 42), ('P', 34), ('S', 42)])
    line = known(bot)
    assert line['gap'] == pytest.approx(40)
    assert line['points'] == ((20,42),(-60,34),(20,42))
    assert all(0 < reach <= 70 and limit == 10 for side,limit,reach in bot.calls if side == 'S')
    assert bot.calls[1][1] < 95


@pytest.mark.parametrize('readings', [
    [('S', None)], [('S', 42), ('P', None)],
    [('S', 42), ('P', 22)], [('S', 42), ('P', 34), ('S', 33)],
    [('S', dict(contact=True, by='current'))],
])
def test_reject_missing_edge_touch_skew_or_recoil(readings):
    assert known(ProbeBot(readings)) is None


def test_incomplete_extension_and_missing_coordinates_stop():
    for result in [dict(contact=False, by='aborted', ext=10),
                   dict(contact=False, by='max_reach', ext=7),
                   dict(contact=False, by='max_reach', ext=float('nan')),
                   dict(contact=True, by='reach', contact_point=(20,float('nan'),0))]:
        with pytest.raises(IncompleteSideWitness):
            known(ProbeBot([('S',result)]))


def test_start_needs_three_distinct_collinear_locations():
    assert starting(ProbeBot([('S',42),('L',40),('P',34),('S',42)]))['gap'] == pytest.approx(40)
    assert starting(ProbeBot([('S',42),('L',None),('P',34),('A',46),('S',42)]))['gap'] == pytest.approx(40)
    assert starting(ProbeBot([('S',42),('L',None),('P',34),('A',None)])) is None
    assert starting(ProbeBot([('S',49),('L',38),('P',38),('S',49)])) is None


def follower():
    f = LoopFollower.__new__(LoopFollower)
    f.a = SimpleNamespace(gap=40., gap_tol=10., right_probe=True)
    f.motion_table={'strafe_left': {'ratio': .7}}
    f.short_probes = f.toe_contacts = True
    f.wall_yaw, f._mark = 0., None
    f.walls = [dict(yaw=0.)]
    f._recovery_count, f.k, f._recovered_at = 0, 12, -1
    f.side_witness_needed = f.front_check_needed = False
    f._straight_chain = SimpleNamespace(stroke=deque([1,2]),readings={3:4})
    f.log = Mock()
    f.strafe = Mock(side_effect=lambda d: d*.7)
    return f


def test_auxiliary_probe_does_not_bridge_committed_or_partial_winding():
    f=follower()
    with f.control_side_probes():
        assert not f._straight_chain.stroke and f._side_witness_active
        with f.control_side_probes():
            assert f._side_witness_active
        assert f._side_witness_active
    assert not f._side_witness_active and f._straight_chain.readings=={3:4}


def middle(answers):
    answers = iter(answers)
    def probe(max_mm):
        gap = next(answers)
        if gap is None:
            return dict(contact=False,ext=max_mm,by='max_reach',gap=None)
        return dict(contact=True,by='current',gap=gap)
    return Mock(side_effect=probe)


def test_established_wall_end_uses_short_then_full_middle_without_extra_sweeps():
    f = follower()
    f.side = middle([None,None])
    f.bot = ProbeBot([])
    assert not f.tracking_side()['contact']
    assert [c.kwargs['max_mm'] for c in f.side.call_args_list] == [52,95]
    assert not f.bot.calls and not f.front_check_needed
    f.strafe.assert_not_called()


def test_real_full_recovery_uses_original_motion_and_middle_probe_order():
    f = follower()
    f.side = middle([None,59,None,40])
    f.bot = ProbeBot([])
    assert f.tracking_side()['gap'] == 40
    assert [c.kwargs['max_mm'] for c in f.side.call_args_list] == [52,95,61,95]
    f.strafe.assert_called_once()
    assert not f.bot.calls


def test_exhausted_middle_recovery_uses_measured_bracket_and_front_guard():
    f=follower()
    f.side=middle([None,59,None,None])
    f.bot=ProbeBot([('S',42),('P',34),('S',42)]*2)
    commands = Mock()
    commands.attach_mock(f.side, 'L')
    commands.attach_mock(f.strafe, 'strafe')
    f.bot.probe = Mock(wraps=f.bot.probe)
    commands.attach_mock(f.bot.probe, 'aux')
    r=f.tracking_side()
    assert r['gap']==pytest.approx(40) and r['source']=='side_span'
    assert f.front_check_needed and f.side_witness_needed
    assert commands.mock_calls[:5] == [
        call.L(max_mm=52), call.L(max_mm=95), call.strafe(f.strafe.call_args.args[0]),
        call.L(max_mm=61), call.L(max_mm=95),
    ]
    assert [cmd.args[0] for cmd in commands.mock_calls[5:]] == ['S','P','S']
    f.strafe.assert_called_once()
    f.k+=1
    assert f.tracking_side()['side_witness'] and f.side_witness_needed
    assert f._verified_side['k'] == f.k and f.front_check_needed


def test_far_bracket_checks_new_stance_and_preserves_clearance():
    f=follower()
    f.side=middle([None,59,None,None])
    f.bot=ProbeBot([('S',55),('P',48),('S',55),('S',44),('P',41),('S',44)])
    found=f.tracking_side()
    assert f.strafe.call_count == 2
    assert 0 < f.strafe.call_args.args[0] <= 48 - 8 - 20
    assert f.side_witness_needed and f.front_check_needed and 40 < found['gap'] < 45


def test_far_bracket_that_cannot_verify_does_not_seek_again():
    f=follower()
    f.side=middle([None,59,None,None])
    f.bot=ProbeBot([('S',55),('P',48),('S',55),('S',None)])
    with pytest.raises(ProbeRecoveryStop,match='side_span_approach_unconfirmed'):
        f.tracking_side()
    assert f.strafe.call_count == 2


def test_two_prior_corrections_leave_no_inward_move_for_alternative_line():
    f = follower()
    f.side = middle([None,59,55,None,None])
    f.bot = ProbeBot([('S',55),('P',48),('S',55)])
    with pytest.raises(ProbeRecoveryStop,match='short_side_contact_unconfirmed'):
        f.tracking_side()
    assert f.strafe.call_count == 2


def test_start_double_miss_physically_acquires_an_alternative_line_first():
    f=follower()
    f.bot=ProbeBot([('S',42),('L',40),('P',34),('S',42)])
    f.bot.last_ap=(False,False)
    f.bot.wall_angle=Mock(return_value=None)
    f.tracking_side=Mock(side_effect=AssertionError('position changes would invalidate the line'))
    assert f.start_wall_angle()['deg']==pytest.approx(5.71059,abs=.0001)


def test_aborted_short_middle_cannot_trigger_alternative_probes():
    f=follower()
    f.side=Mock(return_value=dict(contact=False,ext=32,by='aborted',gap=None))
    f.bot=ProbeBot([])
    with pytest.raises(ProbeRecoveryStop,match='side_probe_incomplete'):
        f.tracking_side()
    assert not f.bot.calls


def test_failed_middle_is_not_repeated_to_acquire_the_start_line():
    bot = ProbeBot([('S',42),('P',34),('A',46),('S',42)])
    line = acquire_side_line(bot, 58, angle_limit=20, yaw_tolerance=3,
                             line_tolerance=6, middle_missed=True)
    assert line['gap'] == pytest.approx(40)
    assert [side for side, _, _ in bot.calls] == ['S','P','A','S']


def test_post_guard_recoil_uses_only_a_still_unused_correction():
    f = follower()
    f.k, f._span_verify, f._recovered_at, f._recovered_gap = 1, True, 1, 46.
    f.bot = ProbeBot([('S',52),('P',50),('S',52),('S',42),('P',40),('S',42)])
    result = f.tracking_side()
    assert f.front_check_needed and f.side_witness_needed
    assert result['gap'] < 45 and f._span_corrected
    f.strafe.assert_called_once()
    # The next observation cannot fund another inward move in this episode.
    assert f.confirm_span_gap(dict(gap=53,points=((20,54),(-60,52),(20,54)))) is None
    f.strafe.assert_called_once()


def test_left_only_comparison_does_not_arm_two_front_recovery():
    f = follower()
    f.a.right_probe = False
    f.bot = ProbeBot([])
    assert f.side_span(starting=True) is None
    assert not f.bot.calls and not f.front_check_needed
