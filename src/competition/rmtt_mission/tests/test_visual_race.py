"""Current pose handoff and continuous navigation regressions."""
import unittest
from unittest.mock import Mock, patch

import numpy as np
import rospy
from rmtt_navigation.msg import NavigationCommand, RoutePath
from rmtt_navigation.geometry import waypoint
import test_competition as helpers


class RaceMissionTest(unittest.TestCase):
    setUp = helpers.MissionTest.setUp
    airborne = helpers.MissionTest.airborne

    def prepare(self, phase='search'):
        self.airborne(phase)
        self.m.servo = helpers.VisualServo(self.m.visual, True, 0)
        self.m.last_pose_stamp = self.m.previous_pose = None
        self.m.target_track_id = 1

    def at(self, stamp, bearing=0, seen=True):
        self.now = rospy.Time.from_sec(stamp)
        self.m.range.header.stamp = self.m.imu.header.stamp = self.now
        self.m.observation = (dict(stamp=stamp, bearing=bearing, roundness=.8,
                                   diameter_px=300, track_id=1) if seen else None)
        return self.m.ring_step(self.now)


    def test_first_pose_handoff_while_forwarding_starts_navigation_immediately(self):
        self.prepare('traverse')
        self.m.forward_since = self.m.pose_acquire_since = rospy.Time(99.9)
        self.m.send_route = Mock()
        self.m.on_pose(waypoint(-1.25, -1.25, 1.7, 0, 'map', rospy.Time(100)))
        command = self.at(100)
        self.assertEqual((self.m.state, self.m.phase), ('CARPET', 'to_start'))
        self.assertEqual(command.linear.x, 0)
        self.m.send_route.assert_called_once()
        self.assertEqual(self.m.stable_poses, 1)

    def test_single_valid_pose_does_not_require_a_jump_baseline_or_frame_count(self):
        self.prepare('traverse')
        self.m.pose_acquire_since = rospy.Time(99)
        self.m.carpet['localization_frames'] = 1000
        self.m.previous_pose = np.array([1000., 1000., 1000.])
        stamp = rospy.Time(100)
        self.m.pose = waypoint(0, 0, 1.7, 0, 'map', stamp)
        self.assertTrue(self.m.update_carpet_pose(stamp))
        self.assertEqual(self.m.stable_poses, 1)
        self.m.pose.header.frame_id = 'wrong'
        self.assertFalse(self.m.update_carpet_pose(stamp))
        self.assertEqual(self.m.stable_poses, 0)


class ContinuousNavigationTest(unittest.TestCase):
    def setUp(self):
        raw = helpers.load('rmtt_mission/config/mission.yaml')
        # A simple local map allows the controller behavior to be isolated.
        raw['map']['bounds'] = dict(x_min_m=-2, x_max_m=2, y_min_m=-2, y_max_m=2)
        raw['map']['obstacles'] = []
        raw['navigation']['planner']['radar_clearance_m'] = 0.0  # Synthetic small-map fixtures.
        with patch('navigation_node.rospy.get_param', return_value=raw), \
                patch('navigation_node.rospy.Publisher'), patch('navigation_node.rospy.Subscriber'), \
                patch('navigation_node.rospy.Timer'):
            self.nav = helpers.Navigation()
        self.nav.pose = waypoint(-1, 0, 1.7, 0, 'map', rospy.Time(100))
        self.nav.route_start = np.array([-1, 0, 1.7])
        self.nav.path = RoutePath().path
        self.nav.path.poses = [waypoint(x, y, 1.7, 0, 'map', rospy.Time(100)) for x, y in ((0, 0), (1, 0))]
        self.nav.arrival_stamp = None

    def control(self, x, y=0, stamp=100):
        self.nav.pose = waypoint(x, y, 1.7, 0, 'map', rospy.Time.from_sec(stamp))
        cmd = NavigationCommand()
        self.nav.control(rospy.Time.from_sec(stamp), cmd)
        return cmd.twist

    def test_intermediate_waypoint_does_not_stop_or_settle(self):
        command = self.control(0)
        self.assertGreater(command.linear.x, .1)
        self.assertEqual(self.nav.index, 1)
        self.assertIsNone(self.nav.settled)

    def test_recoverable_deviation_continues_toward_safe_path(self):
        command = self.control(-.5, .1)
        self.assertEqual(self.nav.status, 'recovering')
        self.assertGreater(command.linear.x, 0)
        self.assertLess(command.linear.y, 0)

    def test_blocked_recovery_requests_replan_and_sends_zero(self):
        self.nav.map['obstacles'] = [dict(x_m=-.5, y_m=.25, radius_m=.08)]
        self.nav.cfg['lookahead'] = .05
        command = self.control(-.5, .5)
        self.assertEqual(self.nav.status, 'replan')
        self.assertEqual((command.linear.x, command.linear.y), (0, 0))

    def test_corner_lookahead_cannot_cut_inflated_obstacle(self):
        self.nav.route_start = np.array([-.8, 0, 1.7])
        self.nav.path.poses = [waypoint(0, 0, 1.7, 0, 'map', rospy.Time(100)),
                               waypoint(0, .8, 1.7, 0, 'map', rospy.Time(100))]
        self.nav.map['obstacles'] = [dict(x_m=-.25, y_m=.25, radius_m=.03)]
        self.nav.cfg['lookahead'] = .7
        command = self.control(-.3)
        direction = np.array([command.linear.x, command.linear.y])
        self.assertGreater(np.linalg.norm(direction), 0)
        # A 0.15 m command look-ahead in this direction is collision-free.
        self.assertTrue(self.nav.segment_clear(np.array([-.3, 0]), np.array([-.3, 0]) + direction))

    def test_goal_arrival_requires_new_poses_and_remains_reached(self):
        self.control(1, stamp=100)
        for _ in range(20):
            self.control(1, stamp=100)
        self.assertNotEqual(self.nav.status, 'reached')
        self.control(1, stamp=100.1)
        self.control(1, stamp=100.21)
        self.assertEqual(self.nav.status, 'reached')
        self.control(1, stamp=100.21)
        self.assertEqual(self.nav.status, 'reached')

    def test_pose_gap_restarts_goal_confirmation(self):
        self.control(1, stamp=100)
        self.control(1, stamp=101)
        self.assertNotEqual(self.nav.status, 'reached')


if __name__ == '__main__':
    unittest.main()
