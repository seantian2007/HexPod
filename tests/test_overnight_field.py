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

    def test_empty_side_stroke_checks_forward_before_turning(self):
        o = LoopFollower.__new__(LoopFollower)
        o.a = SimpleNamespace(seek=25)
        o.pending = ['confirmed touch']
        o.log = lambda **data: None
        calls = []
        readings = iter([False, False, False, True, True])
        def probe(side):
            calls.append(side)
            return {'contact': next(readings), 'gap': 16}
        o.bot = SimpleNamespace(probe=probe)
        o.strafe = lambda d: d
        def advance(d):
            self.assertTrue(o._face_search)
            calls.append('guarded forward')
            o.pending.append('trial')
            return d, None
        o.walk_watching = advance
        self.assertEqual(o.find_face_beyond_end(0), (16, None))
        self.assertEqual(calls, ['A', 'L', 'L', 'guarded forward', 'A', 'L'])
        self.assertEqual(o.pending, ['confirmed touch'])
        self.assertFalse(o._face_search)

    def test_blocked_exterior_trial_undoes_only_its_own_motion(self):
        o = LoopFollower.__new__(LoopFollower)
        o.a = SimpleNamespace(seek=25)
        o.pending = []
        o.log = lambda **data: None
        o.bot = SimpleNamespace(probe=lambda side: {'contact': False, 'gap': None})
        motions = []
        def strafe(d):
            motions.append(('strafe', d))
            return d
        o.strafe = strafe
        o.walk = lambda d: motions.append(('walk', d))
        segments = iter([(40, None),(0,25)])
        o.walk_watching = lambda d: next(segments)
        self.assertEqual(o.find_face_beyond_end(0), (None, None))
        self.assertFalse(o._face_search)
        self.assertEqual(motions, [('strafe', 25), ('strafe', 25), ('walk', -40), ('strafe', -50)])

    def test_front_face_can_be_confirmed_after_rear_stroke_clears_endpoint(self):
        o = LoopFollower.__new__(LoopFollower)
        o.pending = [(50, 50, 'G')]
        o.walls = [{'pts': []}]
        o._apy = []
        o.log = lambda **kwargs: None
        yaw = [90.0]
        o.bot = SimpleNamespace(yaw=lambda: yaw[0], last_ap=(True, False))
        o._turn_in_steps = lambda d: yaw.__setitem__(0, yaw[0] + d)
        def second(reach):
            o.pending.append((20,20,'G'))
            return {'left':True}
        o.front_g = second
        calls = []
        def walk(distance):
            self.assertTrue(o._face_search)
            calls.append(distance)
            return distance,None
        o.walk_watching=walk
        o.sample_side_line = lambda: {'deg':0.,'gap':40.} if len(calls)==3 else None
        o._trial_line = lambda w,points:(45.0,5.0)
        self.assertIsNotNone(o.confirm_enter_front_line(0.,o.pending[0]))
        self.assertEqual(len(calls),3)
        self.assertEqual(len(o.pending),2)
        self.assertFalse(o._face_search)
        self.assertAlmostEqual(yaw[0],45.0)

    def test_front_face_restores_pose_and_drops_rejected_contacts(self):
        o = LoopFollower.__new__(LoopFollower)
        first=(50,50,'G')
        o.pending=[first]
        o.walls=[{'pts':['original']}]
        o._apy=[]
        o.log=lambda **kwargs: None
        yaw=[90.0]
        o.bot=SimpleNamespace(yaw=lambda:yaw[0],last_ap=(False, False))
        o._turn_in_steps=lambda d:yaw.__setitem__(0,yaw[0]+d)
        def second(reach):
            o.pending.append((20,20,'G'))
            return {'left':True}
        def missing():
            o.cur['pts'].append('tentative')
            o._apy.append('tentative')
            return None
        o.front_g=second
        o.sample_side_line=missing
        o.walk_watching=lambda d:(13.,20.)
        rollback=[]
        o.walk=rollback.append
        self.assertIsNone(o.confirm_enter_front_line(0.,first))
        self.assertEqual(rollback,[-13.0])
        self.assertEqual(o.pending,[first])
        self.assertEqual(o.cur['pts'],['original'])
        self.assertEqual(o._apy,[])
        self.assertAlmostEqual(yaw[0],90.)
        self.assertFalse(o._face_search)

    def test_formal_lap_stops_at_closure_with_optional_test_limits(self):
        from unittest.mock import patch
        import exp_follow
        with patch('sys.argv',['exp4_formal.py']):
            args=exp_follow.parse('formal mapping',True)
            self.assertEqual((args.corners,args.max_steps),(0,0))
        with patch('sys.argv',['exp4_formal.py','--max-steps','240']):
            self.assertEqual(exp_follow.parse('formal mapping',True).max_steps,240)

    def test_graph_keeps_only_the_collinear_accepted_probe_sequence(self):
        from utils.backend import provisional_side_frames
        def burst(start):
            return [dict(ev='probe',side=side,frame=start+j,contact=True,contact_point=[0,0,0])
                    for j,side in enumerate(('A','P','L'))]
        events = ([dict(ev='turn_start')] + burst(1)
                  + [dict(ev='step',step_ev='turn_line',off=8.0),dict(ev='motion_start')]
                  + burst(10) + [dict(ev='step',step_ev='turn_line',off=.5)]
                  + [dict(ev='corner')])
        self.assertEqual(provisional_side_frames(events,6.),{1,2,3})
        events[-1]=dict(ev='turn_abort')
        self.assertEqual(provisional_side_frames(events,6.),{1,2,3,10,11,12})

    def test_tentative_advance_preserves_confirmed_front_wall(self):
        follower = LoopFollower.__new__(LoopFollower)
        follower.a = SimpleNamespace(seek=25)
        follower.pending = []
        follower.bot = SimpleNamespace(probe=lambda side: {'contact': False, 'gap': None})
        follower.strafe = lambda distance: distance
        follower.log = lambda **data: None
        def advance(distance):
            follower.pending.append('front observation')
            return 12, 30
        follower.walk_watching = advance
        line = {'gap': 35.0, 'deg': 1.0}
        follower.confirm_enter_front_line = lambda incoming, hint: line if hint == 'front observation' else None
        self.assertEqual(follower.find_face_beyond_end(0), (None, line))
        self.assertEqual(follower.pending, ['front observation'])
        self.assertFalse(follower._face_search)

    def test_winding_ignores_drift_during_a_long_straight_traverse(self):
        from utils.wall_winding import WallWinding
        tracker = WallWinding(60)
        def line(wall, minute, yaw, inline, move=0):
            for i, side in enumerate(('A', 'P', 'L')):
                frame = dict(frame=3000 * (minute + i / 60), imu_yaw=yaw,
                             odo_x=move * i, odo_y=0, odo_yaw=0)
                tracker.observe(wall, side, dict(contact=True, gap=30), frame, inline)
        line(1, 1, 0.5, False)
        tracker.commit(1, 1)
        line(1, 21, 10.5, True)
        line(2, 23, -78.5, False)
        tracker.commit(2, 23)
        self.assertAlmostEqual(tracker.winding(2, .5), -90)
        line(3, 25, -167.5, False, move=2)
        tracker.commit(3, 25)
        self.assertIsNone(tracker.winding(3, .5))
        line(3, 25, -167.5, False)
        self.assertAlmostEqual(tracker.winding(3,.5), -180)
        tracker.discard(2)
        self.assertIsNone(tracker.winding(3, .5))
        self.assertIsNone(tracker.winding(1, None))

    def test_short_face_requires_two_separate_stationary_measurements(self):
        follower = LoopFollower.__new__(LoopFollower)
        follower.walls = [{'pts': ['existing']}]
        follower._apy = []
        follower.log = lambda **data: None
        follower._trial_line = lambda w, hints: (12, 0)
        follower.walk_watching = lambda d: (d, None)
        observations = iter([{'deg': 0, 'gap': 30}, None])
        def observe():
            follower.cur['pts'].append('trial')
            follower._apy.append('trial')
            return next(observations)
        follower.sample_side_line = observe
        follower.probe_side_triplet = lambda: (follower.sample_side_line(), None)
        walked, blocked, accepted, _ = follower.early_shallow_line(12, ['front1','front2'], 0)
        self.assertGreater(walked, 60)
        self.assertIsNone(blocked)
        self.assertIsNone(accepted)
        self.assertEqual(follower.cur['pts'], ['existing'])
        self.assertEqual(follower._apy, [])
        follower.sample_side_line = lambda: {'deg': 0, 'gap': 30}
        self.assertEqual(follower.early_shallow_line(12, [1,2], 0)[2]['gap'], 30)
