from types import SimpleNamespace
from unittest.mock import Mock
import pytest
from x9_loop import LoopFollower

ENTRY = {'deg': -0.955, 'gap_a': 78.0, 'gap_p': 80.0}
LATEST = {'deg': -0.955, 'gap_a': 83.6, 'gap_p': 85.6}
TARGET = -114.655
def fixture(later, first=None, clearance=None, moved=30):
    f = LoopFollower.__new__(LoopFollower)
    f.toe_contacts = f.short_probes = True
    f.a=SimpleNamespace(gap=40,gap_tol=10,right_probe=True)
    f._n_walls=[];f.pending=[];f.mark=f.new_heading=f._turn_in_steps=Mock()
    f.bot=SimpleNamespace(yaw=lambda:-113.7,probe=Mock(return_value={'contact':False,'gap':None,'by':'max_reach','ext':95}))
    f.cancel_turn=Mock()
    f.log=Mock();f.settle=Mock(return_value=True);f.walk=Mock()
    f.walk_watching=Mock(return_value=(moved,None))
    f.probe_side_triplet=Mock(side_effect=[(None,LATEST if first is None else first),(later,None)])
    f.recheck_shallow_face=Mock(return_value={'gap':40.,'deg':-1.} if clearance is None else clearance)
    return f

def test_requires_fresh_second_station_after_extent_limited_recentering():
    observed={'deg':-.5,'gap':40.8}
    f=fixture(observed)
    assert f.confirm_side_transition(-95.17,TARGET,ENTRY)
    f.recheck_shallow_face.assert_called_once_with(LATEST,previous=ENTRY)
    f.walk_watching.assert_called_once_with(30)
    f.settle.assert_called_once_with('concave',-95.17,observed)

@pytest.mark.parametrize('later',[None,{'deg':12,'gap':40}])
def test_second_station_failure_undoes_advance_and_withholds_wall(later):
    f=fixture(later)
    assert not f.confirm_side_transition(-95.17,TARGET,ENTRY)
    f.walk.assert_called_once_with(-30)
    f.cancel_turn.assert_called_once()
    f.settle.assert_not_called()

@pytest.mark.parametrize('bad',[dict(LATEST, gap_a=42),dict(LATEST,gap_p=94),dict(LATEST,deg=5.)])
def test_near_or_different_bearing_or_disagreeing_clearances_do_not_move(bad):
    f=fixture(None,first=bad)
    assert not f.confirm_side_transition(-95.17,TARGET,ENTRY)
    f.recheck_shallow_face.assert_not_called()
    f.walk_watching.assert_not_called()
