"""Regression checks for the field controller's probe attribution and lap reference."""
import unittest
from types import SimpleNamespace
from utils.robot import Robot
from x9_loop import LoopFollower


class OvernightFieldTest(unittest.TestCase):
    def test_gyro_rate_update_preserves_heading(self):
        robot = Robot.__new__(Robot)
        robot.yaw_reference_frame = 100
        robot.yaw_offset_deg = 0.0
        robot.yaw_drift_dpm = 1.0
        frame = {'frame': 3100, 'imu_yaw': 10.0}
        robot._frame = lambda: frame
        robot._event = lambda name, **data: None
        first = robot.yaw()
        robot.update_yaw_rate(-0.5)
        self.assertEqual(first, 9.0)
        self.assertEqual(robot.yaw(), first)
        frame.update(frame=6100, imu_yaw=9.5)
        self.assertEqual(robot.yaw(), 9.0)

    def test_late_reply_from_other_leg(self):
        robot = Robot.__new__(Robot)
        robot._drain = lambda: None
        result = 'probe side=H contact=0 ext=95.0'
        def wait(prefix, timeout):
            if prefix == 'probe ':
                return 'probe side=F contact=1 ext=37.0'
            self.assertEqual(prefix, 'probe side=H ')
            return result
        robot.link = SimpleNamespace(probe=lambda *args: None, wait_for=wait)
        self.assertEqual(robot._probe_once('H', 150, 95, 30, 20, 0, None), result)

    def test_penultimate_similar_corner(self):
        o = LoopFollower.__new__(LoopFollower)
        o.bot = SimpleNamespace(yaw_reference_frame=0)
        o.walls = [{}, {'yaw': -22.5}]
        o.gyro_drift = lambda: 0
        o._wall_rates = {}
        o._wid = 16
        o.closed = False
        o.log = lambda **data: None
        o.wall_dir = lambda index: -22.5 if index == 1 else o.wall_yaw
        o.corners = [dict(corner_deg=-22.5, x=0, y=0, kind='concave') for _ in range(16)]
        o.wall_yaw = -360
        self.assertFalse(o.loop_closed())
        o.wall_yaw -= 22.5
        o.corners.append(dict(o.corners[0]))
        o._wid += 1
        self.assertTrue(o.loop_closed())
