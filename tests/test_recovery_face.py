from contextlib import nullcontext
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

from x9_loop import LoopFollower, ProbeRecoveryStop
from utils.side_witness import IncompleteSideWitness


def setup():
    return SimpleNamespace(bot=SimpleNamespace(yaw=lambda: 7.), wall_yaw=10., _mark=None, _wid=3,
                           a=SimpleNamespace(gap=40., gap_tol=10., step=50.), dist=100., k=8,
                           toe_contacts=True, short_probes=True, paired_front=True,
                           control_side_probes=nullcontext, front_check_needed=False, log=Mock())


def check(f):
    LoopFollower.check_outward_after_recovery(f)


def test_repeated_recovery_checks_an_outward_face_before_permitting_any_motion():
    f=setup()
    face=dict(angle=28., points=[(-60.,22.), (0.,48.), (20.,57.)])
    with patch('x9_loop.acquire_side_line',return_value=face) as measure:
        check(f)
        f.k+=2; f.dist+=48
        check(f)
    measure.assert_called_once()
    assert f.front_check_needed and f._new_bend==(3,10.,35.)
    assert f._last_witness_site is None


@pytest.mark.parametrize('advance,steps,newwall,angle', [
    (0.,2,False,28.), (48.,7,False,28.), (48.,2,True,28.), (48.,2,False,3.)])
def test_repeated_recovery_requires_travel_same_wall_and_a_distinct_tangent(advance,steps,newwall,angle):
    f=setup()
    with patch('x9_loop.acquire_side_line',return_value=dict(angle=angle,points=[(0.,30.)])):
        check(f)
        f.k+=steps
        f.dist+=advance
        f._wid+=int(newwall)
        check(f)
    assert not hasattr(f,'_new_bend')


def test_interrupted_witness_cannot_authorize_motion():
    f=setup()
    f._stop_probe_recovery=Mock(side_effect=ProbeRecoveryStop('side_witness_incomplete'))
    check(f)
    f.k+=2
    f.dist+=48
    with patch('x9_loop.acquire_side_line',side_effect=IncompleteSideWitness('P timed out')):
        with pytest.raises(ProbeRecoveryStop):
            check(f)
    assert f.front_check_needed and not hasattr(f,'_new_bend')
