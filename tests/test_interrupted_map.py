"""A probe interrupt must leave the saved partial map on its last committed wall."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from exp_follow import ExpFollower
from utils.backend import wall_trial_frames
from utils.wall_winding import WallWinding
from x9_loop import ProbeRecoveryStop


def make_follower():
    f = ExpFollower.__new__(ExpFollower)
    f._mark, f._wid, f.widx = None, 0, 0
    f.wall_yaw, f.toe_contacts = -20., True
    f.walls = [dict(pts=['original'], yaw=-20.)]
    f.pending, f._apy, f._n_walls = [], [(0., 0, -20.)], [2.]
    f._straight_chain = WallWinding(60.)
    f._straight_chain.readings[0] = ['original direction']
    f.pose = [0., 0.]
    f.bot = Mock()
    f.bot.link.frame = dict(frame=100)
    f.bot.yaw.return_value = -20.
    f.log = Mock()
    f.rlog = SimpleNamespace(ctx={'wall': 0}, ev=Mock())
    return f


def test_stop_in_real_turn_cancels_wall_index_and_keeps_travel():
    f = make_follower()
    f.ekf, f.new_wall = SimpleNamespace(sig_n=3., n=8.), False
    f.mark()
    f.wall_yaw = None
    f.cur['pts'].append('tentative wall')
    f.pending.append('tentative front')
    f._apy.append((1., 1, -80.))
    f._straight_chain.readings[1] = ['unconfirmed direction']
    f.pose[:] = [25., -5.]
    with pytest.raises(ProbeRecoveryStop):
        f._stop_probe_recovery('probe_interrupted', side='A')
    assert f.widx == f._wid == f.rlog.ctx['wall'] == 0
    assert f._mark is None and f.pending == [] and f.cur['pts'] == ['original']
    assert f.wall_yaw == -20. and f._apy == [(0., 0, -20.)] and f._n_walls == [2.]
    assert f._straight_chain.readings == {0: ['original direction']} and f.pose == [25., -5.]
    f.rlog.ev.assert_called_with('turn_abort')
    f.bot.turn.assert_not_called()
    f.bot.walk.assert_not_called()
    f.bot.strafe.assert_not_called()


def test_stop_in_heading_check_discards_only_the_staged_observations():
    f = make_follower()

    def interrupt():
        f.cur['pts'].append('unverified line')
        f._apy.append((1., 0, -45.))
        f._straight_chain.readings[0].append('unverified direction')
        f.pose[:] = [10., 5.]
        f.bot.link.frame = dict(frame=175)
        f._stop_probe_recovery('probe_interrupted', side='P')

    f.wall_angle_any = interrupt
    with pytest.raises(ProbeRecoveryStop):
        f.heading_align()
    assert f.widx == f._wid == f.rlog.ctx['wall'] == 0
    assert f._mark is None and f.cur['pts'] == ['original'] and f.pose == [10., 5.]
    assert f._apy == [(0., 0, -20.)] and f._straight_chain.readings == {0: ['original direction']}
    f.rlog.ev.assert_not_called()
    f.bot.turn.assert_not_called()
    f.bot.walk.assert_not_called()
    f.bot.strafe.assert_not_called()
    stop = f.log.call_args.kwargs
    assert stop['discard_heading_after_frame'] == 100
    events = [dict(ev='turn_start', frame=20),
              dict(ev='turn_start', frame=60), dict(ev='turn_abort', frame=72),
              dict(ev='step', step_ev='lap_stop', frame=175, discard_heading_after_frame=100)]
    assert wall_trial_frames(events) == ([20], [(60, 72), (101, 175)])
