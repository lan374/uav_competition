"""Initial-yaw crossing variants: real mission ticks and bidirectional search."""
import math
import unittest

import rospy
from tf.transformations import quaternion_from_euler

import test_competition as helpers
from rmtt_mission.heading_search import HeadingSearch, ROTATE_SEARCH


class HeadingSearchTest(unittest.TestCase):
    def setUp(self):
        helpers.MissionTest.setUp(self)
        helpers.MissionTest.airborne(self)
        self.m.servo = helpers.VisualServo(self.m.visual, True, 0)
        self.m.heading_search = HeadingSearch(self.m.visual)

    def step(self, stamp, bearing=None, yaw=0):
        self.now = rospy.Time.from_sec(stamp)
        self.m.range.header.stamp = self.m.imu.header.stamp = self.now
        q = quaternion_from_euler(0, 0, yaw)
        o = self.m.imu.orientation
        o.x, o.y, o.z, o.w = q
        self.m.observation = None if bearing is None else dict(stamp=stamp, bearing=bearing)
        return self.m.ring_step(self.now)

    def test_branch_search_before_first_sighting(self):
        command = self.step(100)
        if ROTATE_SEARCH:
            self.assertGreater(command.angular.z, 0)
            self.assertEqual(command.linear.y, 0)
        else:
            self.assertEqual(command.angular.z, 0)
            self.assertGreater(command.linear.y, 0)
        self.assertEqual(command.linear.z, 0)

    def test_return_yaw_and_center_together_then_never_resume_rotation_search(self):
        command = self.step(100, bearing=.1, yaw=.4)
        self.assertLess(command.angular.z, 0)
        self.assertGreater(command.linear.y, 0)
        self.assertAlmostEqual(math.cos(.4) * command.linear.x - math.sin(.4) * command.linear.y, 0)
        command = self.step(100.1, yaw=.4)
        self.assertLess(command.angular.z, 0)
        # Missing-circle search is lateral in the reference frame during rotation.
        map_forward = math.cos(.4) * command.linear.x - math.sin(.4) * command.linear.y
        self.assertAlmostEqual(map_forward, 0)
        self.assertGreater(command.linear.y, 0)
        self.assertFalse(self.m.heading_search.command(100.1, .4, 0)[2])

    def test_alignment_is_pure_reference_lateral_for_both_yaws_and_wrap(self):
        for reference, yaw, bearing in ((0, .4, .1), (0, -.4, -.1),
                                         (1.2, 1.5, -.1),
                                         (math.pi - .02, -math.pi + .2, .1)):
            with self.subTest(reference=reference, yaw=yaw):
                self.m.initial_yaw = reference
                command = self.step(100, bearing=bearing, yaw=yaw)
                wx = math.cos(yaw) * command.linear.x - math.sin(yaw) * command.linear.y
                wy = math.sin(yaw) * command.linear.x + math.cos(yaw) * command.linear.y
                forward = math.cos(reference) * wx + math.sin(reference) * wy
                lateral = -math.sin(reference) * wx + math.cos(reference) * wy
                self.assertAlmostEqual(forward, 0)
                self.assertGreater(lateral * math.sin(yaw + bearing - reference), 0)
                self.assertLessEqual(math.hypot(command.linear.x, command.linear.y),
                                     self.m.visual['max_lateral_command'] + 1e-12)
                self.assertEqual(command.linear.z, 0)

    def test_alignment_side_uses_reference_not_live_camera_side(self):
        # Camera sees the target right, but relative to the initial heading it
        # lies left. Translating camera-right here would be the wrong search.
        command = self.step(100, bearing=-.1, yaw=.4)
        self.assertGreater(command.linear.y, 0)
        self.assertLess(command.angular.z, 0)
        # A ray >90deg from reference must not invert the lateral sign.
        command = self.step(100.1, bearing=.1, yaw=2.)
        self.assertGreater(math.sin(2.) * command.linear.x + math.cos(2.) * command.linear.y, 0)

    def test_alignment_confirmation_clears_both_body_components(self):
        self.m.initial_yaw = .5
        first = self.step(100, bearing=.01, yaw=.51)
        self.assertEqual((first.linear.x, first.linear.y), (0, 0))
        final = self.step(100.4, bearing=.01, yaw=.51)
        self.assertEqual(self.m.phase, 'descend')
        self.assertEqual((final.linear.x, final.linear.y), (0, 0))

    def test_centered_ring_cannot_commit_with_wrong_heading(self):
        self.step(100, bearing=0, yaw=.2)
        self.step(101, bearing=0, yaw=.2)
        self.assertEqual(self.m.phase, 'align')
        self.assertIsNone(self.m.aligned_since)

    def test_commit_exact_reference_and_keep_it_through_lowering_and_forward(self):
        self.step(100, bearing=0, yaw=.01)
        self.step(101, bearing=0, yaw=.01)
        self.assertEqual(self.m.phase, 'descend')
        self.assertEqual(self.m.commit_yaw, 0)  # Do not latch current residual .01.
        cmd = self.step(101.1, yaw=.08)
        self.assertLess(cmd.angular.z, 0)
        self.assertLess(cmd.linear.z, 0)
        self.assertEqual((cmd.linear.x, cmd.linear.y), (0, 0))
        self.m.range.range = self.m.flight['fixed_height_m']
        cmd = self.step(101.2, yaw=.08)
        self.assertEqual(self.m.phase, 'traverse')
        cmd = self.step(130, yaw=.08)
        self.assertAlmostEqual(cmd.linear.x, self.m.crossing['forward_command'] * math.cos(.08))
        self.assertAlmostEqual(cmd.linear.y, -self.m.crossing['forward_command'] * math.sin(.08))
        self.assertEqual(cmd.linear.z, 0)
        self.assertLess(cmd.angular.z, 0)

    def assert_reference_velocity(self, command, yaw, reference, speed):
        # Rotate output back into the yaw reference axes, independently of the
        # implementation: no commanded cross-track velocity may remain.
        world_x = math.cos(yaw) * command.linear.x - math.sin(yaw) * command.linear.y
        world_y = math.sin(yaw) * command.linear.x + math.cos(yaw) * command.linear.y
        forward = math.cos(reference) * world_x + math.sin(reference) * world_y
        lateral = -math.sin(reference) * world_x + math.cos(reference) * world_y
        self.assertAlmostEqual(forward, speed)
        self.assertAlmostEqual(lateral, 0)
        self.assertEqual(command.linear.z, 0)

    def test_forward_direction_stays_fixed_for_both_yaw_signs_and_angle_wrap(self):
        for reference, yaw in ((0, .2), (0, -.2), (1.2, 1.4),
                               (math.pi - .02, -math.pi + .06)):
            with self.subTest(reference=reference, yaw=yaw):
                self.m.phase = 'traverse'
                self.m.commit_yaw = reference
                command = self.step(101, yaw=yaw)
                self.assert_reference_velocity(command, yaw, reference, self.m.crossing['forward_command'])

    def test_first_forward_command_after_descent_uses_same_reference(self):
        self.m.phase = 'descend'
        self.m.commit_yaw = .4
        self.m.range.range = self.m.flight['fixed_height_m']
        command = self.step(101, yaw=.5)
        self.assertEqual(self.m.phase, 'traverse')
        self.assert_reference_velocity(command, .5, .4, self.m.crossing['forward_command'])

    def test_final_speed_limit_preserves_reference_direction(self):
        self.m.phase = 'traverse'
        self.m.commit_yaw = .4
        self.m.crossing['forward_command'] = .2
        self.m.limits['linear_xy'] = .15
        self.step(101, yaw=.6)
        self.m.tick(None)
        command = self.m.velocity_pub.publish.call_args.args[0]
        self.assert_reference_velocity(command, .6, .4, .15)

    def test_angle_wrap_returns_short_way_and_missing_imu_holds(self):
        self.m.initial_yaw = math.pi - .01
        cmd = self.step(100, bearing=0, yaw=-math.pi + .1)
        self.assertLess(cmd.angular.z, 0)
        self.m.imu.header.stamp = rospy.Time(99)
        cmd = self.m.ring_step(self.now)
        self.assertEqual((cmd.linear.x, cmd.linear.y, cmd.linear.z, cmd.angular.z), (0, 0, 0, 0))

    def test_start_requires_measured_initial_yaw(self):
        self.m.state, self.m.flight_owned = 'IDLE', False
        self.m.imu = None
        result = self.m.start(None)
        self.assertFalse(result.success)
        self.m.takeoff_pub.publish.assert_not_called()

    def test_sweep_reverses_and_covers_both_sides_without_expanding(self):
        policy = HeadingSearch(self.m.visual)
        policy.found = True
        position, minimum, maximum = 0., 0., 0.
        directions = set()
        for i in range(201):
            _, lateral, rotate = policy.command(i * .1, 0, 0)
            self.assertFalse(rotate)
            position += lateral * .1
            minimum, maximum = min(minimum, position), max(maximum, position)
            directions.add(1 if lateral > 0 else -1)
        self.assertEqual(directions, {-1, 1})
        self.assertLess(minimum, -.08)
        self.assertGreater(maximum, .08)
        # Command-time envelope, not a claim about actual aircraft displacement.
        limit = policy.speed * policy.leg_time + 3 * policy.speed * .1
        self.assertLessEqual(max(abs(minimum), abs(maximum)), limit)
        policy.pause()
        before = policy.elapsed
        policy.command(1000, 0, 0)
        self.assertEqual(policy.elapsed, before)


if __name__ == '__main__':
    unittest.main()
