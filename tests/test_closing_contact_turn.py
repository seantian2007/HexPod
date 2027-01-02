"""Loop-closure decisions at the first geometric return in a low-friction home lap."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from x9_loop import LoopFollower


# Corner commits up to the first verified return, from home_B, mu=0.20, seed 11.
CORNERS = [
    (-95.7, 721, 301), (-22.4, 417, -928), (-45.9, 346, -1003),
    (-119.9, -397, -1010), (77.6, -55, -399), (-91.5, -383, -107),
    (-93.0, 55, 360), (-90.6, 888, -509),
]


def lap(*, toe=True, gyro=-351.2, winding=-354.99, return_kind='concave',
        return_angle=-90.6, return_x=888, has_reference=True):
    follower = LoopFollower.__new__(LoopFollower)
    follower.toe_contacts = toe
    follower.bot = SimpleNamespace(yaw_reference_frame=0 if has_reference else None)
    follower._wid = len(CORNERS)
    follower.walls = [{}, {'yaw': 0}]
    follower._wall_rates = {}
    follower.wall_yaw = winding
    follower.wall_dir = lambda i: 0 if i == 1 else gyro
    follower.gyro_drift = lambda: -1.045
    follower.log = Mock()
    follower.corners = []
    follower.closed = False
    for idx, (angle, x, y) in enumerate(CORNERS):
        kind = 'concave' if angle < 0 else 'convex'
        if idx == len(CORNERS) - 1:
            angle, kind, x = return_angle, return_kind, return_x
        follower.record_corner(dict(kind=kind, corner_deg=angle, x=x, y=y))
        if idx == 0:
            # Two wall-heading corrections of -11.7 and -3.7 degrees.
            follower.corners[0]['corner_deg'] = -111.1
    return follower


def test_first_geometric_return_after_heading_corrections():
    follower = lap()
    assert follower.loop_closed()
    follower.log.assert_any_call(ev='closing_contact_turn_match', opening=-95.7, returning=-90.6)
    assert follower.corners[0]['corner_deg'] == -111.1


@pytest.mark.parametrize('changes', [
    {'winding': -330}, {'gyro': -295}, {'gyro': 351.2}, {'has_reference': False},
    {'return_kind': 'convex'}, {'return_angle': -75.6}, {'return_x': 8000},
    {'toe': False},
])
def test_contact_angle_cannot_override_missing_evidence(changes):
    assert not lap(**changes).loop_closed()


def test_partial_visit_needs_a_complete_winding():
    follower = lap()
    follower.corners = follower.corners[:2]
    assert not follower.loop_closed()


def test_line_measurement_uses_the_live_gyro_correction_without_modifying_telemetry():
    from utils.robot import Robot

    frame = dict(frame=0, imu_yaw=0., odo_x=0., odo_y=0., odo_yaw=0.)
    bot = SimpleNamespace(probe_model='toe', probe=lambda *_: dict(contact=True, gap=35., by='current'),
                          link=SimpleNamespace(frame=frame), wall_angle=lambda *args: None,
                          yaw_reference_frame=3000., yaw_offset_deg=1., yaw_drift_dpm=2.)
    bot.frame_heading = lambda packet: Robot.frame_heading(bot, packet)
    args = SimpleNamespace(gap_model='sim', gait='ripple', ctrl='ekf', gap=40., gap_tol=10.,
                           right_probe=True, short_probes=True, step=50., side_every=2)
    follower = LoopFollower(bot, args)
    for side, number in zip('APL', [6000, 6100, 6200]):
        frame.update(frame=number, imu_yaw=70. + 1. + 2. * (number - 3000.) / 3000.)
        bot.probe(side)
    direction = follower._straight_chain.readings[follower._wid][-1]
    assert direction.yaw == pytest.approx(70.)
    assert frame['imu_yaw'] > 73.
