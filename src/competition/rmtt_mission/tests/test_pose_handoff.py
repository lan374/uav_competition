"""Post-traverse first-pose handoff through actual callbacks/control ticks."""
import unittest
from unittest.mock import Mock

import rospy
from rmtt_navigation.geometry import waypoint
import test_competition as helpers


class FirstPoseHandoffTest(unittest.TestCase):
    setUp = helpers.MissionTest.setUp
    airborne = helpers.MissionTest.airborne

    def pose(self, stamp=None):
        return waypoint(-1.25, -1.25, 1.7, 0, 'map', self.now if stamp is None else stamp)

    def advance(self, stamp):
        self.now = rospy.Time.from_sec(stamp)
        self.m.range.header.stamp = self.m.imu.header.stamp = self.now

    def commit(self):
        self.m.observation = dict(stamp=self.now.to_sec(), bearing=0, roundness=1, diameter_px=300)
        self.m.target_lock_count = self.m.visual['target_lock_frames']
        self.m.target_lock_stamp = self.now.to_sec()
        self.m.aligned_since = self.now - rospy.Duration(self.m.visual['alignment_settle_s'] + .01)
        self.m.ring_step(self.now)
        self.assertEqual(self.m.phase, 'descend')
        self.m.range.range = self.m.flight['fixed_height_m']
        self.m.ring_step(self.now)
        self.assertEqual((self.m.state, self.m.phase), ('RING', 'traverse'))

    def test_one_pose_publishes_actual_start_route_and_stops_forward_in_same_tick(self):
        for use_yaw in (True, False):
            with self.subTest(use_yaw=use_yaw):
                self.airborne('traverse')
                self.m.pose = None
                self.m.servo = helpers.VisualServo(self.m.visual, use_yaw, 0)
                self.m.planner.plan.return_value = [[-1.25, -1.25]]
                self.m.path_pub.reset_mock()
                self.m.on_pose(self.pose())
                self.m.tick(None)
                self.assertEqual((self.m.state, self.m.phase), ('CARPET', 'to_start'))
                self.assertEqual(self.m.stable_poses, 1)
                self.m.path_pub.publish.assert_called_once()
                route = self.m.path_pub.publish.call_args.args[0]
                end = route.path.poses[-1].pose.position
                self.assertEqual([end.x, end.y], self.m.carpet['start_xy_m'])
                cmd = self.m.velocity_pub.publish.call_args.args[0]
                self.assertEqual((cmd.linear.x, cmd.linear.y), (0, 0))

    def test_approach_pose_is_not_used_and_entry_discards_cached_pose(self):
        self.airborne('search')
        self.m.forward_since = rospy.Time(99.8)
        self.m.on_pose(self.pose())
        self.assertIsNotNone(self.m.pose)
        self.m.servo = helpers.VisualServo(self.m.visual, True, 0)
        self.m.observation = dict(stamp=100, bearing=.04, roundness=1, diameter_px=300)
        self.m.target_lock_count = self.m.visual['target_lock_frames']
        self.m.ring_step(self.now)
        self.assertEqual(self.m.state, 'RING')
        self.assertIsNone(self.m.pose_acquire_since)
        self.commit()
        self.assertIsNone(self.m.pose)
        self.assertEqual(self.m.pose_acquire_since, rospy.Time(100))
        self.m.send_route = Mock()
        self.advance(100.1)
        self.m.ring_step(self.now)
        self.m.send_route.assert_not_called()
        self.m.on_pose(self.pose())
        self.m.ring_step(self.now)
        self.m.send_route.assert_called_once()
        self.assertEqual(self.m.phase, 'to_start')

    def test_replayed_pre_entry_or_equal_timestamp_never_triggers(self):
        self.airborne('search')
        self.commit()
        self.m.send_route = Mock()
        self.advance(100.1)
        for stamp in (99.9, 100, 100):
            self.m.on_pose(self.pose(rospy.Time.from_sec(stamp)))
            self.m.ring_step(self.now)
        self.m.send_route.assert_not_called()
        self.assertEqual(self.m.state, 'RING')

    def test_invalid_messages_do_not_poison_next_valid_pose(self):
        self.airborne('traverse')
        self.m.send_route = Mock()
        invalid = []
        p = self.pose(); p.header.frame_id = 'wrong'; invalid.append(p)
        p = self.pose(); p.pose.position.x = float('nan'); invalid.append(p)
        p = self.pose(); p.pose.orientation.w = 0; invalid.append(p)
        invalid.extend(self.pose(rospy.Time.from_sec(t)) for t in (0, 99, 101))
        for pose in invalid:
            with self.subTest(pose=str(pose)):
                self.m.on_pose(pose)
                self.m.ring_step(self.now)
                self.m.send_route.assert_not_called()
        # A future stamp must not become eligible simply as time catches up.
        self.advance(101)
        self.m.ring_step(self.now)
        self.m.send_route.assert_not_called()
        self.m.on_pose(self.pose())
        self.m.ring_step(self.now)
        self.m.send_route.assert_called_once()

    def test_pose_that_expires_before_control_tick_does_not_handoff(self):
        self.airborne('traverse')
        self.m.send_route = Mock()
        self.m.on_pose(self.pose())
        self.advance(100.9)
        self.m.ring_step(self.now)
        self.m.send_route.assert_not_called()
        self.assertEqual(self.m.state, 'RING')

    def test_future_cache_is_cleared_at_traverse_entry(self):
        self.airborne('search')
        self.m.pose = self.pose(rospy.Time(101))
        self.commit()
        self.assertIsNone(self.m.pose)


    def test_valid_pose_ends_forward_even_after_long_wait(self):
        self.airborne('traverse')
        self.advance(130)
        self.m.send_route = Mock()
        self.m.on_pose(self.pose())
        command = self.m.ring_step(self.now)
        self.assertEqual((self.m.state, self.m.phase), ('CARPET', 'to_start'))
        self.assertEqual(command.linear.x, 0)
        self.m.send_route.assert_called_once()


    def test_radar_entry_commits_to_direct_landing_return(self):
        self.airborne('traverse')
        self.m.planner = helpers.CompetitionMission.make_planner(self.m, self.m.cfg['navigation'])
        self.m.send_route = Mock()
        self.m.on_pose(waypoint(-.3, -.45, 1.4, 0, 'map', self.now))
        self.m.tick(None)
        self.assertEqual((self.m.state, self.m.phase), ('CARPET', 'radar_return'))
        self.m.send_route.assert_not_called()
        self.m.land_pub.publish.assert_not_called()
        self.advance(100.1)
        self.m.on_pose(self.pose())
        self.m.tick(None)
        self.assertEqual(self.m.phase, 'radar_return')
        self.m.send_route.assert_not_called()

    def test_last_flight_pose_in_wider_band_connects_before_planning(self):
        self.airborne('traverse')
        self.m.planner = helpers.CompetitionMission.make_planner(self.m, self.m.cfg['navigation'])
        self.assertAlmostEqual(self.m.planner.safety_margin, .10)
        self.m.on_pose(waypoint(-.19, -1.06, 1.4, 0, 'map', self.now))
        self.m.tick(None)
        self.assertEqual((self.m.state, self.m.phase), ('CARPET', 'recover_clearance'))
        self.m.path_pub.publish.assert_not_called()
        self.advance(100.1)
        self.m.on_pose(waypoint(-.19, -1.25, 1.4, 0, 'map', self.now))
        self.m.tick(None)
        self.assertEqual((self.m.state, self.m.phase), ('CARPET', 'to_start'))
        self.m.path_pub.publish.assert_called_once()
        self.m.land_pub.publish.assert_not_called()

    def test_outside_pose_enters_map_then_publishes_start_route(self):
        import math
        self.airborne('traverse')
        self.m.planner = helpers.CompetitionMission.make_planner(self.m, self.m.cfg['navigation'])
        self.m.on_pose(waypoint(-1.8, -1.25, 1.4, math.pi / 2, 'map', self.now))
        self.m.tick(None)
        self.assertEqual((self.m.state, self.m.phase), ('CARPET', 'enter_map'))
        self.m.path_pub.publish.assert_not_called()
        self.m.land_pub.publish.assert_not_called()
        self.m.tick(None)
        cmd = self.m.velocity_pub.publish.call_args.args[0]
        self.assertAlmostEqual(cmd.linear.x, 0, places=7)
        self.assertLess(cmd.linear.y, 0)  # map +x becomes body right at yaw +90 degrees.
        self.assertAlmostEqual(abs(cmd.linear.y), self.m.limits['linear_xy'])
        self.assertEqual(cmd.linear.z, 0)
        # Crossing just into the allowed boundary does not start A* on an edge cell.
        self.advance(100.1)
        edge = self.m.planner.bounds[0] + self.m.planner.safety_margin + .001
        self.m.on_pose(waypoint(edge, -1.25, 1.4, math.pi / 2, 'map', self.now))
        self.m.tick(None)
        self.assertEqual(self.m.phase, 'enter_map')
        x, y = self.m.entry_xy
        self.advance(100.2)
        # Inside the map is enough; do not require 2.5 cm accuracy at the entry point.
        self.m.on_pose(waypoint(x, y + .10, 1.4, math.pi / 2, 'map', self.now))
        self.m.tick(None)
        self.assertEqual((self.m.state, self.m.phase), ('CARPET', 'to_start'))
        route = self.m.path_pub.publish.call_args.args[0]
        end = route.path.poses[-1].pose.position
        self.assertEqual([end.x, end.y], self.m.carpet['start_xy_m'])
        self.m.land_pub.publish.assert_not_called()

    def test_entry_point_avoids_radar_and_routes_around_it_inside_map(self):
        planner = helpers.CompetitionMission.make_planner(self.m, self.m.cfg['navigation'])
        for start in ((-1.8, -1.25), (1.8, 1.25), (0, -1.8), (0, 1.8)):
            with self.subTest(start=start):
                entry = planner.entry_point(start)
                self.assertTrue(planner.inside(entry))
                self.assertTrue(planner.obstacle_clear(start, entry))
                path = planner.plan(entry, self.m.carpet['start_xy_m'])
                self.assertTrue(all(planner.clear(a, b) for a, b in zip(path[:-1], path[1:])))


if __name__ == '__main__':
    unittest.main()
