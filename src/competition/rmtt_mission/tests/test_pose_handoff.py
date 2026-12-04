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
        self.m.servo.step = Mock(return_value=(0, 0, 0, True))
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
        self.advance(100.5)
        self.m.ring_step(self.now)
        self.m.send_route.assert_not_called()
        self.assertEqual(self.m.state, 'RING')

    def test_future_cache_is_cleared_at_traverse_entry(self):
        self.airborne('search')
        self.m.pose = self.pose(rospy.Time(101))
        self.commit()
        self.assertIsNone(self.m.pose)

    def test_pose_cutoff_uses_actual_entry_time_not_control_tick_start(self):
        self.airborne('search')
        self.m.observation = dict(stamp=100, bearing=0, roundness=1, diameter_px=300)
        self.m.target_lock_count = self.m.visual['target_lock_frames']
        self.m.servo.step = Mock(return_value=(0, 0, 0, True))
        tick_start = self.now
        self.now = rospy.Time.from_sec(100.1)
        self.m.ring_step(tick_start)
        self.assertEqual(self.m.pose_acquire_since, self.now)
        self.m.send_route = Mock()
        self.advance(100.2)
        self.m.on_pose(self.pose(rospy.Time.from_sec(100.05)))
        self.m.ring_step(self.now)
        self.m.send_route.assert_not_called()
        self.m.on_pose(self.pose())
        self.m.ring_step(self.now)
        self.m.send_route.assert_called_once()

    def test_valid_pose_takes_priority_over_forward_budget_stop(self):
        self.airborne('traverse')
        self.m.forward_time = self.m.crossing['duration_s']
        self.m.send_route = Mock()
        self.m.on_pose(self.pose())
        command = self.m.ring_step(self.now)
        self.assertEqual((self.m.state, self.m.phase), ('CARPET', 'to_start'))
        self.assertEqual(command.linear.x, 0)
        self.m.send_route.assert_called_once()

    def test_no_pose_stops_on_budget_then_times_out_to_landing(self):
        for budget in ('forward', 'wall', 'blind'):
            with self.subTest(budget=budget):
                self.airborne('traverse')
                self.m.send_route = Mock()
                self.m.land_pub.reset_mock()
                if budget == 'forward':
                    self.m.forward_time = self.m.crossing['duration_s']
                elif budget == 'wall':
                    self.m.forward_since = self.now - rospy.Duration(self.m.crossing['max_duration_s'] + 1)
                else:
                    self.m.blind_time = self.m.crossing['max_blind_duration_s']
                command = self.m.ring_step(self.now)
                self.assertEqual((self.m.state, self.m.phase), ('CARPET', 'acquire_pose'))
                self.assertEqual((command.linear.x, command.linear.y), (0, 0))
                self.m.send_route.assert_not_called()
                self.advance(self.now.to_sec() + self.m.carpet['localization_timeout_s'] + .1)
                self.m.tick(None)
                self.assertEqual(self.m.state, 'LAND')
                self.m.land_pub.publish.assert_called_once()
                self.m.send_route.assert_not_called()

    def test_budget_before_traverse_cannot_enable_pose_handoff(self):
        self.airborne('search')
        self.m.forward_since = rospy.Time(99)
        self.m.forward_time = self.m.crossing['duration_s']
        self.m.send_route = Mock()
        self.m.ring_step(self.now)
        self.m.on_pose(self.pose())
        self.m.carpet_step(self.now)
        self.m.send_route.assert_not_called()
        self.assertEqual(self.m.phase, 'acquire_pose')

    def test_existing_map_entry_check_still_rejects_unsafe_pose(self):
        self.airborne('traverse')
        self.m.planner.clear.return_value = False
        self.m.send_route = Mock()
        self.m.on_pose(self.pose())
        self.m.tick(None)
        self.assertEqual(self.m.state, 'LAND')
        self.m.send_route.assert_not_called()
        self.m.land_pub.publish.assert_called_once()


if __name__ == '__main__':
    unittest.main()
