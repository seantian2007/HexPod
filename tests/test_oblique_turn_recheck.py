"""Two-stop side measurements from the December 28 G-to-A attempt."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from x9_loop import LoopFollower


class EndOfTrace(Exception):
    """The next decision needs an observation outside the recorded pair."""


FRONT = (-326.1, -729.5, 'F', dict(side='G', probe_frame=98920))
INCOMING = -141.3


def recheck(first_l=65.6, second_l=None, second_angle=-3.2, second_provisional=False, strafe_mm=11.7):
    f = LoopFollower.__new__(LoopFollower)
    f.toe_contacts = True
    f.a = SimpleNamespace(step=50, seek=40)
    f.walls = [dict(pts=[])]
    f.pose = [-183.0, -436.4]
    f.log = Mock()
    yaw = [-224.9]
    readings = iter([dict(deg=-2.5, gap_a=52.8, gap_p=58.0),
                     dict(deg=second_angle, gap_a=54.8, gap_p=61.6, provisional=second_provisional)])
    middle = iter([first_l, second_l])

    def probe(side):
        assert side == 'L'
        gap = next(middle)
        return dict(contact=gap is not None, gap=gap)

    def strafe(amount):
        assert amount == 20
        f.pose[:] = [-192.1, -443.9]
        yaw[0] = -224.0
        return strafe_mm

    def stop_at_end(*args):
        raise EndOfTrace()

    f.bot = SimpleNamespace(yaw=lambda: yaw[0], wall_angle=lambda _: next(readings), probe=probe,
                            turn=stop_at_end)
    f.strafe = strafe
    f.walk_watching = stop_at_end
    return f


def test_two_signed_headings_and_pre_turn_toe_support_one_face_after_lateral_check():
    f = recheck()
    line = f.stepped_turn(INCOMING, first=0, max_turn=155, front_hint=FRONT)
    assert line == dict(deg=-3.2, gap=pytest.approx(58.2))
    event = f.log.call_args.kwargs
    assert event['ev'] == 'turn_line_repeat'
    assert (event['corner'], event['change'], event['front_frame']) == (-85.9, 0.2, 98920)
    assert event['front_error_mm'] < 30


@pytest.mark.parametrize('hint,options', [
    (None, {}),
    ((0, 0, 'F', dict(probe_frame=12)), {}),
    (FRONT, dict(first_l=None)),
    (FRONT, dict(first_l=90)),
    (FRONT, dict(second_l=90)),
    (FRONT, dict(second_angle=3.0)),
    (FRONT, dict(second_provisional=True)),
    (FRONT, dict(strafe_mm=0)),
])
def test_uncorroborated_evidence_cannot_commit_the_trial(hint, options):
    f = recheck(**options)
    with pytest.raises(EndOfTrace):
        f.stepped_turn(INCOMING, first=0, max_turn=155, front_hint=hint)
    assert 'turn_line_repeat' not in [call.kwargs['ev'] for call in f.log.call_args_list]


def test_measured_ap_commands_also_respect_the_turn_budget():
    f = recheck()
    headings = [-140.0]
    f.bot.yaw = lambda: headings[-1]
    f.bot.turn = lambda amount: headings.append(headings[-1] + amount)
    f.bot.wall_angle = lambda _: dict(deg=-22, gap_a=38, gap_p=86)
    assert f.stepped_turn(0, first=0, max_turn=155) is None
    assert headings == [-140.0, -155.0]
