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

    def test_waypoint_legs_keep_clearance_without_large_inflation(self):
        from rmtt_navigation.geometry import point_segment_distance
        self.setup_route()
        planner = self.m.planner
        points = [self.m.carpet['start_xy_m']] + self.m.carpet['via_points_xy_m'] + [self.m.carpet['goal_xy_m']]
        route = [points[0]]
        for a, b in zip(points, points[1:]):
            route += planner.plan(a, b)[1:]
        fixture = nav_fixtures.ContinuousNavigationTest()
        fixture.setUp()
        follower = fixture.nav
        follower.map = self.m.cfg['map']
        follower.margin = planner.safety_margin
        follower.radar_clearance = self.m.cfg['navigation']['planner']['radar_clearance_m']
        self.assertAlmostEqual(follower.margin, .1)
        self.assertAlmostEqual(follower.radar_clearance, 0.)
        self.assertTrue(planner.inside((-1.35, -1.35)))  # Boundary not inflated again.
        for a, b in zip(route, route[1:]):
            self.assertTrue(follower.segment_clear(a, b))
            for o in self.m.cfg['map']['obstacles']:
                self.assertGreater(point_segment_distance([o['x_m'], o['y_m']], a, b), .70)
        self.assertFalse(follower.segment_clear((-.8, -1.), (.2, -1.)))
        self.assertFalse(self.m.in_radar([-.3, -1.1]))  # .65m is not judge entry.

    def test_navigation_speed_increase_reaches_driver_without_speeding_up_ring(self):
        self.setup_route()
        self.m.limits = self.m.cfg['navigation']['controller']['command_limit']
        fixture = nav_fixtures.ContinuousNavigationTest()
        fixture.setUp()
        command = fixture.control(-1)
        self.assertAlmostEqual(command.linear.x, .25)
        self.m.command.twist = command
        self.m.tick(None)
        actual = self.m.velocity_pub.publish.call_args.args[0]
        self.assertAlmostEqual(actual.linear.x, .25)
        self.m.state, self.m.phase = 'RING', 'traverse'
        self.m.pose = None
        self.m.crossing['forward_command'] = 3.0
        self.m.tick(None)
        actual = self.m.velocity_pub.publish.call_args.args[0]
        self.assertAlmostEqual(actual.linear.x, .15)
        self.assertEqual(actual.linear.y, 0)

    def test_faster_follower_still_slows_near_waypoint(self):
        fixture = nav_fixtures.ContinuousNavigationTest()
        fixture.setUp()
        nav = fixture.nav
        vx, vy = self.m.carpet['via_points_xy_m'][0]
        nav.route_start = __import__('numpy').array([vx - 1, vy, 1.4])
        nav.path.poses = [waypoint(vx, vy, 1.4, 0, 'map', self.now)]
        command = fixture.control(vx - .16, vy)
        self.assertGreater(command.linear.x, 0)
        self.assertLess(command.linear.x, .15)
        self.assertEqual(command.linear.y, 0)
        self.assertNotEqual(nav.status, 'reached')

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
        self.assertEqual(self.m.phase, 'to_via')
        # Each independently published route must finish its current waypoint,
        # never using the loose finish radius to advance either turn early.
        for index, (vx, vy) in enumerate(self.m.carpet['via_points_xy_m']):
            self.assertEqual(self.m.via_index, index)
            self.assertEqual(self.m.phase, 'to_via')
            target = nav.path.poses[-1].pose.position
            self.assertEqual((target.x, target.y), (vx, vy))
            for _ in range(3):
                deliver(vx - .25, vy, self.now.to_sec() + .11)
            self.assertEqual(self.m.phase, 'to_via')
            self.assertEqual(self.m.via_index, index)
            for _ in range(3):
                deliver(vx, vy, self.now.to_sec() + .11)
        self.assertEqual(self.m.phase, 'to_goal')
        for goal in list(nav.path.poses):
            p = goal.pose.position
            deliver(p.x, p.y, self.now.to_sec() + .11)
        x, y = self.m.carpet['goal_xy_m']
        for _ in range(3):
            deliver(x, y, self.now.to_sec() + .11)
        self.assertEqual(self.m.state, 'LAND')
        self.m.land_pub.publish.assert_called_once()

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

    def test_waypoint_destination_survives_map_reentry_and_planning_recovery(self):
        self.setup_route()
        self.m.phase = self.m.carpet_goal_phase = 'to_via'
        self.m.via_index = 1
        self.advance(100.1, x=-1.6)
        self.m.carpet_step(self.now)
        self.assertEqual(self.m.phase, 'enter_map')
        x, y = self.m.entry_xy
        self.advance(100.2, x=x, y=y)
        self.m.send_route = Mock()
        self.m.carpet_step(self.now)
        self.m.send_route.assert_called_once_with(self.m.carpet['via_points_xy_m'][1], self.now)
        self.assertEqual(self.m.phase, 'to_via')
        self.advance(100.3, x=-.12, y=-1.)
        self.m.carpet_step(self.now)
        self.assertEqual(self.m.phase, 'recover_clearance')
        self.assertEqual(self.m.carpet_goal_phase, 'to_via')
        self.advance(100.4)
        self.m.carpet_step(self.now)
        self.assertEqual(self.m.phase, 'to_via')
        self.m.send_route.assert_called_with(self.m.carpet['via_points_xy_m'][1], self.now)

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

    def test_radar_entry_latches_return_even_after_leaving_disk(self):
        self.setup_route()
        self.advance(100.1, x=-.3, y=-.45)
        command = self.m.carpet_step(self.now)
        self.assertEqual(self.m.phase, 'radar_return')
        self.assertGreater(command.linear.x, 0)
        self.assertGreater(command.linear.y, 0)
        self.assertEqual(command.linear.z, 0)
        self.m.cancel_pub.publish.assert_called_once()
        self.m.land_pub.publish.assert_not_called()
        self.advance(100.2)
        self.m.carpet_step(self.now)
        self.assertEqual(self.m.phase, 'radar_return')
        self.m.cancel_pub.publish.assert_called_once()

    def test_annulus_reconnects_without_radar_fallback_and_preserves_goal(self):
        import numpy as np
        from rmtt_navigation.geometry import point_segment_distance
        self.setup_route()
        self.m.phase = 'to_goal'
        self.advance(100.1, x=-.12, y=-1.)
        command = self.m.carpet_step(self.now)
        self.assertEqual(self.m.phase, 'recover_clearance')
        self.assertEqual(self.m.carpet_goal_phase, 'to_goal')
        self.assertLess(command.linear.y, 0)
        self.assertGreater(np.hypot(command.linear.x, command.linear.y), 0)
        self.assertEqual(command.linear.z, 0)
        self.assertFalse(self.m.in_radar([-.12, -1.]))
        # Simulate the connection at 20Hz; every movement segment avoids real disks.
        p = np.array([-.12, -1.])
        for i in range(1, 241):
            self.advance(100.1 + i * .05, x=p[0], y=p[1])
            command = self.m.carpet_step(self.now)
            if self.m.phase == 'to_goal':
                break
            q = p + .05 * np.array([command.linear.x, command.linear.y])
            for o in self.m.cfg['map']['obstacles']:
                self.assertGreaterEqual(point_segment_distance([o['x_m'], o['y_m']], p, q), o['radius_m'])
            p = q
        self.assertEqual(self.m.phase, 'to_goal')
        self.m.land_pub.publish.assert_not_called()

    def test_judge_radius_is_strict_and_both_radars_trigger(self):
        self.setup_route()
        self.assertFalse(self.m.in_radar([.2, -.45]))
        self.assertTrue(self.m.in_radar([.199, -.45]))
        self.assertFalse(self.m.in_radar([-.12, -1.]))
        self.advance(100.1, x=.35, y=.55)
        self.m.carpet_step(self.now)
        self.assertEqual(self.m.phase, 'radar_return')

    def test_return_waits_for_pose_resumes_and_lands_even_when_normal_finish_hold(self):
        self.setup_route()
        self.m.carpet['land_at_finish'] = False  # Explicit hold option must not suppress radar fallback landing.
        self.m.nav = self.m.command = None  # Direct return does not depend on follower acknowledgements.
        self.advance(100.1, x=-.3, y=-.45)
        self.m.carpet_step(self.now)
        self.now = rospy.Time(102)
        self.assertEqual(self.m.carpet_step(self.now), Twist())
        self.assertEqual(self.m.phase, 'radar_return')
        self.advance(102.1)
        self.assertGreater(self.m.carpet_step(self.now).linear.x, 0)
        self.advance(103, x=1.25, y=1.25)
        self.assertEqual(self.m.carpet_step(self.now), Twist())
        self.now = rospy.Time.from_sec(103.3)
        self.m.carpet_step(self.now)  # Same sample cannot confirm arrival.
        self.m.land_pub.publish.assert_not_called()
        self.advance(103.3, x=1.25, y=1.25)
        self.m.carpet_step(self.now)
        self.assertEqual(self.m.state, 'LAND')
        self.m.land_pub.publish.assert_called_once()

    def test_return_arrival_restarts_after_sample_gap_or_leaving_goal(self):
        self.setup_route()
        self.advance(100.1, x=-.3, y=-.45)
        self.m.carpet_step(self.now)
        for stamp, x, y in ((101, 1.25, 1.25), (102, 1.25, 1.25),
                            (102.1, 1., 1.), (102.2, 1.25, 1.25)):
            self.advance(stamp, x=x, y=y)
            self.m.carpet_step(self.now)
            self.m.land_pub.publish.assert_not_called()
        self.advance(102.41, x=1.25, y=1.25)
        self.m.carpet_step(self.now)
        self.m.land_pub.publish.assert_called_once()

    def test_return_uses_map_to_body_transform_and_holds_heading(self):
        import math
        self.setup_route()
        self.advance(100.1, x=-.3, y=-.45)
        self.m.pose = waypoint(-.3, -.45, 1.4, math.pi / 2, 'map', self.now)
        command = self.m.carpet_step(self.now)
        self.assertGreater(command.linear.x, 0)
        self.assertLess(command.linear.y, 0)
        self.assertAlmostEqual(command.angular.z, 0)
        self.advance(100.2, x=-.3, y=-.45)
        command = self.m.carpet_step(self.now)
        self.assertGreater(command.angular.z, 0)
        self.assertEqual(command.linear.z, 0)


if __name__ == '__main__':
    unittest.main()
