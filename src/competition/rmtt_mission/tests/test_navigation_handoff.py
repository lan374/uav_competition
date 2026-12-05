"""Recoverable navigation handoff, tested through real callbacks and control ticks."""
import unittest
from unittest.mock import Mock, patch

import rospy
from geometry_msgs.msg import Twist
from rmtt_navigation.geometry import waypoint
from rmtt_navigation.msg import NavigationCommand, RoutePath
import test_competition as helpers
import test_visual_race as nav_fixtures


class FollowerRecoveryTest(unittest.TestCase):
    def setUp(self):
        fixture = nav_fixtures.ContinuousNavigationTest()
        fixture.setUp()
        self.nav = fixture.nav
        self.nav.cmd_pub, self.nav.status_pub = Mock(), Mock()
        self.now = rospy.Time(100)
        timer = patch('navigation_node.rospy.Time.now', side_effect=lambda: self.now)
        timer.start()
        self.addCleanup(timer.stop)

    def path(self):
        route = RoutePath()
        route.route_id = 7
        route.path.header.frame_id = 'map'
        route.path.poses = [waypoint(1, 0, 1.4, 0, 'map', self.now)]
        return route

    def pose(self, x=-1, z=1.4, yaw=0):
        return waypoint(x, 0, z, yaw, 'map', self.now)

    def tick(self):
        self.nav.tick(None)
        return self.nav.cmd_pub.publish.call_args.args[0].twist

    def test_path_before_pose_waits_and_then_drives_without_resending(self):
        self.nav.pose = None
        self.nav.on_path(self.path())
        self.assertEqual(self.nav.status, 'waiting_pose')
        self.assertEqual(self.tick(), Twist())
        self.nav.on_pose(self.pose())
        command = self.tick()
        self.assertEqual(self.nav.status, 'active')
        self.assertEqual(self.nav.route_id, 7)
        self.assertGreater(command.linear.x, 0)
        self.assertEqual(command.linear.z, 0)

    def test_pose_gap_sends_zero_then_same_route_resumes(self):
        self.nav.on_path(self.path())
        self.assertGreater(self.tick().linear.x, 0)
        self.now = rospy.Time(101)
        self.assertEqual(self.tick(), Twist())
        self.assertEqual(self.nav.status, 'pose_lost')
        self.nav.on_pose(self.pose())
        self.assertGreater(self.tick().linear.x, 0)
        self.assertEqual(self.nav.route_id, 7)
        self.assertEqual(self.nav.status, 'active')

    def test_planar_goal_does_not_wait_for_height_or_yaw_and_never_changes_height(self):
        self.nav.on_path(self.path())
        for stamp in (100, 100.1, 100.21):
            self.now = rospy.Time.from_sec(stamp)
            self.nav.on_pose(self.pose(x=1, z=.2, yaw=1))
            command = self.tick()
            self.assertEqual(command.linear.z, 0)
        self.assertEqual(self.nav.status, 'reached')

    def test_nonplanar_legacy_mode_still_uses_height(self):
        self.nav.cfg['planar'] = False
        self.nav.on_path(self.path())
        self.nav.on_pose(self.pose(x=1, z=.2))
        command = self.tick()
        self.assertGreater(command.linear.z, 0)
        self.assertNotEqual(self.nav.status, 'reached')

    def test_no_commands_after_explicit_cancel_even_if_pose_returns(self):
        from std_msgs.msg import UInt64
        self.nav.on_path(self.path())
        self.nav.on_cancel(UInt64(data=7))
        self.nav.on_pose(self.pose())
        self.assertEqual(self.tick(), Twist())
        self.assertEqual(self.nav.status, 'cancelled')


class MissionRecoveryTest(unittest.TestCase):
    setUp = helpers.MissionTest.setUp
    airborne = helpers.MissionTest.airborne

    def setup_route(self):
        self.airborne('traverse')
        self.m.planner = helpers.CompetitionMission.make_planner(self.m, self.m.cfg['navigation'])
        self.m.on_pose(waypoint(-1.25, -1.25, 1.4, 0, 'map', self.now))
        self.assertTrue(self.m.start_carpet_navigation(self.now))
        self.m.nav.header.stamp = self.now
        self.m.nav.route_id, self.m.nav.status = self.m.route, 'active'
        self.m.command = NavigationCommand()
        self.m.command.route_id = self.m.route
        self.m.command.header.stamp = self.now
        self.m.command.twist.linear.x = .08
        self.m.cancel_pub.reset_mock()

    def advance(self, stamp, x=-1.25, y=-1.25):
        self.now = rospy.Time.from_sec(stamp)
        self.m.on_pose(waypoint(x, y, 1.4, 0, 'map', self.now))

    def test_pose_loss_retains_mission_and_resumes_with_fresh_stream(self):
        self.setup_route()
        route_id = self.m.route
        self.now = rospy.Time(101)
        self.assertEqual(self.m.carpet_step(self.now), Twist())
        self.assertEqual((self.m.state, self.m.phase), ('CARPET', 'to_start'))
        self.m.cancel_pub.publish.assert_not_called()
        self.advance(101.1)
        self.m.nav.header.stamp = self.m.command.header.stamp = self.now
        self.assertEqual(self.m.carpet_step(self.now).linear.x, .08)
        self.assertEqual(self.m.route, route_id)

    def test_actual_handoff_callbacks_tolerate_route_before_follower_pose(self):
        self.airborne('traverse')
        fixture = nav_fixtures.ContinuousNavigationTest()
        fixture.setUp()
        nav = fixture.nav
        nav.pose = None
        nav.cmd_pub, nav.status_pub = Mock(), Mock()
        nav.cmd_pub.publish.side_effect = self.m.on_command
        nav.status_pub.publish.side_effect = self.m.on_nav
        self.m.path_pub.publish.side_effect = nav.on_path
        self.m.planner = helpers.CompetitionMission.make_planner(self.m, self.m.cfg['navigation'])
        pose = waypoint(-1.25, -1.25, 1.4, 0, 'map', self.now)
        self.m.on_pose(pose)
        self.m.tick(None)
        self.assertEqual((self.m.state, self.m.phase), ('CARPET', 'to_start'))
        self.assertEqual(nav.status, 'waiting_pose')
        nav.tick(None)
        self.m.tick(None)
        self.assertEqual(self.m.state, 'CARPET')
        nav.on_pose(pose)
        nav.tick(None)
        self.assertEqual(nav.status, 'active')
        self.assertEqual(self.m.nav.route_id, self.m.route)
        self.assertEqual(self.m.command.route_id, self.m.route)
        self.assertEqual(self.m.command.twist.linear.z, 0)

        def deliver(x, y, stamp):
            self.now = rospy.Time.from_sec(stamp)
            # Deliberately keep height/yaw away from route targets: this is 2D navigation.
            sample = waypoint(x, y, .3, .7, 'map', self.now)
            self.m.on_pose(sample)
            nav.on_pose(sample)
            nav.tick(None)
            self.m.tick(None)

        for stamp in (100.1, 100.21):
            deliver(-1.25, -1.25, stamp)
        self.assertEqual(self.m.phase, 'to_goal')
        for goal in list(nav.path.poses):
            p = goal.pose.position
            deliver(p.x, p.y, self.now.to_sec() + .11)
        x, y = self.m.carpet['goal_xy_m']
        for _ in range(3):
            deliver(x, y, self.now.to_sec() + .11)
        self.assertEqual(self.m.state, 'COMPLETE')
        self.m.land_pub.publish.assert_not_called()

    def test_missing_ack_or_stale_command_waits_without_cancelling(self):
        self.setup_route()
        self.m.nav = None
        self.assertEqual(self.m.carpet_step(self.now), Twist())
        self.m.nav = helpers.NavigationStatus()
        self.m.nav.header.stamp, self.m.nav.route_id = self.now, self.m.route
        self.m.nav.status = 'active'
        self.m.command.header.stamp = rospy.Time(98)
        self.assertEqual(self.m.carpet_step(self.now), Twist())
        self.m.command.header.stamp = self.now
        self.assertEqual(self.m.carpet_step(self.now).linear.x, .08)
        self.m.cancel_pub.publish.assert_not_called()

    def test_reentry_keeps_goal_destination_instead_of_returning_to_start(self):
        self.setup_route()
        self.m.phase = 'to_goal'
        self.advance(100.1, x=-1.6)
        self.assertEqual(self.m.carpet_step(self.now), Twist())
        self.assertEqual(self.m.phase, 'enter_map')
        x, y = self.m.entry_xy
        self.advance(100.2, x=x, y=y)
        self.m.send_route = Mock()
        self.m.carpet_step(self.now)
        self.m.send_route.assert_called_once_with(self.m.carpet['goal_xy_m'], self.now)
        self.assertEqual(self.m.phase, 'to_goal')

    def test_planning_failure_waits_and_retries_without_landing(self):
        self.airborne('traverse')
        self.m.send_route = Mock(side_effect=[ValueError('No path this sample'), None])
        self.m.on_pose(waypoint(-1.25, -1.25, 1.4, 0, 'map', self.now))
        self.m.start_carpet_navigation(self.now)
        self.assertEqual((self.m.state, self.m.phase), ('CARPET', 'plan'))
        self.m.land_pub.publish.assert_not_called()
        self.advance(100.1)
        self.m.carpet_step(self.now)
        self.assertEqual(self.m.send_route.call_count, 1)
        self.advance(100.9)
        self.m.carpet_step(self.now)
        self.assertEqual(self.m.send_route.call_count, 2)
        self.assertEqual(self.m.phase, 'to_start')

    def test_radar_pose_during_route_pauses_and_usable_pose_resumes(self):
        self.setup_route()
        self.advance(100.1, x=-.3, y=-.45)
        self.assertEqual(self.m.carpet_step(self.now), Twist())
        self.m.cancel_pub.publish.assert_not_called()
        self.m.land_pub.publish.assert_not_called()
        self.advance(100.2)
        self.m.nav.header.stamp = self.m.command.header.stamp = self.now
        self.assertEqual(self.m.carpet_step(self.now).linear.x, .08)


if __name__ == '__main__':
    unittest.main()
