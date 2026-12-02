"""Offline regressions for temporal vision, continuous crossing and navigation."""
import math
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from rmtt_navigation.msg import NavigationCommand, RoutePath
from rmtt_navigation.geometry import waypoint
import test_competition as helpers


class TrackingTest(unittest.TestCase):
    def setUp(self):
        calibration = helpers.camera()
        calibration['distortion_coefficients']['data'] = [0] * 5
        self.detector = helpers.RingImageDetector(
            helpers.load('rmtt_perception/config/perception.yaml'), calibration)

    @staticmethod
    def frame(x=480, occluded=False):
        frame = np.full((720, 960), 180, np.uint8)
        # Outer top is outside the image; the inner opening is visible.
        cv2.ellipse(frame, (x, 210), (200, 245), 0, 0, 360, 20, -1)
        cv2.ellipse(frame, (x, 210), (150, 170), 0, 0, 360, 140, -1)
        if occluded:
            cv2.rectangle(frame, (x - 40, 335), (x + 40, 450), 240, -1)
            cv2.rectangle(frame, (x - 25, 350), (x + 25, 405), 10, 5)
        return frame

    def test_inner_outline_survives_clipped_outer_and_lower_marker(self):
        for occluded in (False, True):
            with self.subTest(occluded=occluded):
                self.detector.reset()
                found, _ = self.detector.detect(self.frame(occluded=occluded), 1.0)
                self.assertIsNotNone(found)
                self.assertAlmostEqual(found['u'], 480, delta=5)
                self.assertAlmostEqual(found['v'], 210, delta=6)
                self.assertAlmostEqual(found['diameter_px'], 340, delta=15)

    def test_moving_occluded_target_is_fitted_in_each_new_frame(self):
        identity = None
        modes = []
        for i in range(16):
            found, _ = self.detector.detect(self.frame(400 + 5 * i, i >= 5), 1 + i * 0.125)
            self.assertIsNotNone(found, 'frame %d' % i)
            self.assertAlmostEqual(found['u'], 400 + 5 * i, delta=6)
            identity = identity or found['track_id']
            self.assertEqual(identity, found['track_id'])
            modes.append(found['tracking_mode'])
        self.assertGreater(modes.count('track'), 10)

    def test_short_loss_preserves_identity_but_never_returns_prediction(self):
        first, _ = self.detector.detect(self.frame(300), 1.0)
        self.assertIsNotNone(first)
        blank = np.full((720, 960), 180, np.uint8)
        missing, _ = self.detector.detect(blank, 1.125)
        self.assertIsNone(missing)
        distractor, _ = self.detector.detect(self.frame(720), 1.25)
        self.assertIsNone(distractor)
        found, _ = self.detector.detect(self.frame(310), 1.375)
        self.assertEqual(first['track_id'], found['track_id'])
        self.assertAlmostEqual(found['u'], 310, delta=6)

    def test_expired_memory_assigns_new_identity(self):
        first, _ = self.detector.detect(self.frame(300), 1.0)
        found, _ = self.detector.detect(self.frame(720), 3.0)
        self.assertIsNotNone(found)
        self.assertNotEqual(first['track_id'], found['track_id'])

    def test_disabled_tracking_detects_independently_without_target_memory(self):
        settings = helpers.load('rmtt_perception/config/perception.yaml')
        settings['ellipse_detection']['enable_tracking'] = False
        self.detector = helpers.RingImageDetector(settings, helpers.camera())
        for i, x in enumerate((300, 720, 310)):
            found, _ = self.detector.detect(self.frame(x), 1 + i * .125)
            self.assertIsNotNone(found)
            self.assertAlmostEqual(found['u'], x, delta=6)
            self.assertIsNone(found['track_id'])
            self.assertEqual(found['tracking_mode'], 'detect_only')
            self.assertIsNone(self.detector.last)
        missing, _ = self.detector.detect(np.full((720, 960), 180, np.uint8), 1.5)
        self.assertIsNone(missing)
        self.assertNotIn('retaining identity', self.detector.reason)
        repeated, _ = self.detector.detect(self.frame(), 1.5)
        self.assertIsNone(repeated)

    def test_tracking_switch_defaults_on_and_rejects_string_boolean(self):
        settings = helpers.load('rmtt_perception/config/perception.yaml')
        settings['ellipse_detection'].pop('enable_tracking')
        self.assertTrue(helpers.RingImageDetector(settings, helpers.camera()).enable_tracking)
        settings['ellipse_detection']['enable_tracking'] = 'false'
        with self.assertRaisesRegex(ValueError, 'enable_tracking'):
            helpers.RingImageDetector(settings, helpers.camera())

    def test_repeated_or_reversed_timestamps_are_not_new_observations(self):
        self.detector.detect(self.frame(), 1.0)
        for stamp in (1.0, 0.9):
            found, _ = self.detector.detect(self.frame(490), stamp)
            self.assertIsNone(found)

    def test_small_contours_filtered_by_extent(self):
        frame = np.full((720, 960), 180, np.uint8)
        for x in range(100, 900, 50):
            cv2.circle(frame, (x, 360), 8, 0, 2)
        found, _ = self.detector.detect(frame, 1)
        self.assertIsNone(found)

    def test_real_scene_prefers_inner_outline_even_with_outer_crop(self):
        scene = cv2.imread(str(helpers.ROOT / 'rmtt_mission/tests/fixtures/checkerboard_ring_scene.png'), 0)
        for crop in (0, 55, 75):
            with self.subTest(top_crop=crop):
                rings, _ = self.detector.gray_rings(scene[crop:])
                self.assertEqual(len(rings), 1)
                center, axes, _ = rings[0]['ellipse']
                self.assertAlmostEqual(center[0], 600, delta=10)
                self.assertAlmostEqual(center[1], 249 - crop, delta=12)
                self.assertGreater(min(axes), 300)
                self.assertLess(max(axes), 360)


class ServoTimingTest(unittest.TestCase):
    def setUp(self):
        self.config = helpers.load('rmtt_mission/config/mission.yaml')['visual_servo']
        self.servo = helpers.VisualServo(self.config, True, 0)

    @staticmethod
    def observation(stamp, bearing=0):
        return dict(stamp=stamp, bearing=bearing, roundness=0.8, diameter_px=300)

    def test_frames_captured_before_stop_cannot_authorize_blind_motion(self):
        for now, stamp in ((10, 9.3), (10.1, 9.5), (10.2, 9.7)):
            self.assertFalse(self.servo.step(now, self.observation(stamp), 0)[3])
        self.assertEqual(self.servo.aligned, 0)
        for now, stamp in ((10.3, 10.1), (10.5, 10.3), (10.7, 10.5)):
            command = self.servo.step(now, self.observation(stamp), 0)
        self.assertTrue(command[3])

    def test_damping_brakes_lateral_motion_and_does_not_differentiate_yaw(self):
        self.servo.step(1, self.observation(1, .05), 0)
        command = self.servo.step(1.1, self.observation(1.1, .02), 0)
        self.assertLess(command[1], self.config['lateral_gain'] * math.tan(.02))
        self.servo.reset()
        for stamp, bearing, yaw in ((1, .05, 0), (1.1, .03, .02)):
            o = self.observation(stamp, bearing)
            o.update(capture_bearing=bearing, relative_capture_yaw=yaw)
            self.servo.step(stamp, o, yaw)
        self.assertAlmostEqual(self.servo.bearing_rate, 0)

    def test_heading_integral_is_bounded_and_reduces_persistent_residual(self):
        first = self.servo.heading_command(1, .03)
        for i in range(1, 100):
            command = self.servo.heading_command(1 + i * .1, .03)
        self.assertGreater(command, first)
        self.assertLessEqual(command, self.config['max_yaw_command'])
        for i in range(100, 300):
            self.servo.heading_command(1 + i * .1, 3.0)
        self.assertLessEqual(abs(self.servo.yaw_integral), self.config['max_yaw_command'] / 3)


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

    def test_coarse_alignment_approaches_then_loss_stops_translation(self):
        self.prepare()
        self.at(100, .03)
        command = self.at(100.125, .03)
        self.assertGreater(command.linear.x, 0)
        self.assertGreater(command.linear.y, 0)
        self.assertNotEqual(self.m.phase, 'traverse')
        held = self.at(100.25, seen=False)
        self.assertEqual((held.linear.x, held.linear.y), (0, 0))
        self.assertFalse(self.m.blind_allowed)

    def test_traverse_keeps_correcting_and_brakes_large_error(self):
        self.prepare('traverse')
        self.m.forward_since = rospy.Time(99)
        command = self.at(100, .03)
        self.assertGreater(command.linear.y, 0)
        self.assertGreater(command.linear.x, 0)
        self.assertLess(command.linear.x, self.m.crossing['forward_command'])
        command = self.at(100.125, .12)
        self.assertEqual(command.linear.x, 0)
        self.assertGreater(command.linear.y, 0)
        self.assertFalse(self.m.blind_allowed)

    def test_brief_loss_during_correction_holds_and_resumes_same_target(self):
        self.prepare('traverse')
        self.at(100, .03)
        held = self.at(100.125, seen=False)
        self.assertEqual((held.linear.x, held.linear.y), (0, 0))
        self.assertEqual(self.m.state, 'RING')
        resumed = self.at(100.25, .025)
        self.assertGreater(resumed.linear.x, 0)
        self.assertGreater(resumed.linear.y, 0)

    def test_blind_motion_brakes_when_heading_drifts(self):
        self.prepare('traverse')
        self.m.imu.orientation.z = math.sin(.12 / 2)
        self.m.imu.orientation.w = math.cos(.12 / 2)
        command = self.at(100, seen=False)
        self.assertEqual(command.linear.x, 0)
        self.assertLess(command.angular.z, 0)

    def test_forward_wall_clock_limit_includes_waiting(self):
        self.prepare('traverse')
        self.m.forward_since = rospy.Time(80)
        self.m.forward_time = .5
        command = self.at(100)
        self.assertEqual(self.m.state, 'CARPET')
        self.assertEqual(command.linear.x, 0)

    def test_unaccepted_size_jump_cannot_send_forward(self):
        self.prepare('traverse')
        self.at(100)
        self.at(100.125)
        self.m.observation['diameter_px'] = 900
        self.m.observation['stamp'] = 100.13
        self.assertEqual(self.m.ring_step(rospy.Time.from_sec(100.13)).linear.x, 0)

    def test_capture_yaw_compensation_preserves_raw_measurement(self):
        self.prepare()
        self.m.observation = dict(stamp=99.9, bearing=.08, capture_yaw=.1)
        current = self.m.control_observation(self.now, .16)
        self.assertAlmostEqual(current['bearing'], .02)
        self.assertEqual(self.m.observation['bearing'], .08)

    def test_independent_detections_can_confirm_alignment_and_traverse(self):
        self.prepare()
        settings = helpers.load('rmtt_perception/config/perception.yaml')
        settings['ellipse_detection']['enable_tracking'] = False
        calibration = helpers.camera()
        calibration['distortion_coefficients']['data'] = [0] * 5
        calibration['camera_matrix']['data'] = [900, 0, 480, 0, 900, 360, 0, 0, 1]
        detector = helpers.RingImageDetector(settings, calibration)
        for i in range(8):
            self.now = rospy.Time.from_sec(100 + i * .125)
            self.m.range.header.stamp = self.m.imu.header.stamp = self.now
            self.m.observation, _ = detector.detect(TrackingTest.frame(), self.now.to_sec())
            command = self.m.ring_step(self.now)
        self.assertEqual(self.m.phase, 'traverse')
        self.assertTrue(self.m.blind_allowed)
        self.assertGreater(command.linear.x, 0)

    def test_stable_pose_handoff_while_forwarding_retains_confirmations(self):
        self.prepare('traverse')
        self.m.forward_since = self.m.pose_acquire_since = rospy.Time(99.9)
        self.m.send_route = Mock()
        for i in range(self.m.carpet['localization_frames']):
            stamp = 100 + i * .05
            self.m.pose = waypoint(-1.25, -1.25, 1.7, 0, 'map', rospy.Time.from_sec(stamp))
            command = self.at(stamp)
            if i == 0:
                self.assertEqual(self.m.state, 'RING')
                # Reusing one pose cannot satisfy the localization count.
                for _ in range(20):
                    self.m.ring_step(self.now)
                self.assertEqual(self.m.stable_poses, 1)
        self.assertEqual((self.m.state, self.m.phase), ('CARPET', 'acquire_pose'))
        self.assertEqual(command.linear.x, 0)
        self.m.carpet_step(self.now)
        self.m.send_route.assert_called_once()
        self.assertEqual(self.m.phase, 'to_start')

    def test_bad_pose_frame_jump_and_gap_do_not_accumulate(self):
        self.prepare()
        self.m.pose_acquire_since = rospy.Time(99)
        for i in range(10):
            stamp = rospy.Time.from_sec(100 + i * .05)
            self.m.pose = waypoint(i % 2, 0, 1.7, 0, 'map', stamp)
            self.assertFalse(self.m.update_carpet_pose(stamp))
        self.assertEqual(self.m.stable_poses, 1)
        self.m.pose.header.frame_id = 'wrong'
        self.assertFalse(self.m.update_carpet_pose(stamp))
        self.assertEqual(self.m.stable_poses, 0)

    def test_blind_budget_survives_visual_reacquisition(self):
        self.prepare('traverse')
        self.m.crossing['max_blind_duration_s'] = .30
        self.m.forward_since = rospy.Time(99.9)
        self.at(100, seen=False)
        self.at(100.20, seen=False)
        self.at(100.25)
        self.at(100.45)
        self.at(100.65)
        self.assertTrue(self.m.blind_allowed)
        self.assertAlmostEqual(self.m.blind_time, .25)
        self.at(100.70, seen=False)
        result = self.at(100.80, seen=False)
        self.assertEqual(result.linear.x, 0)
        self.assertEqual(self.m.state, 'CARPET')

    def test_total_forward_budget_counts_approach_and_is_not_reset_by_commit(self):
        self.prepare()
        self.m.crossing['duration_s'] = .7
        self.at(100)
        self.at(100.125)
        self.at(100.325)
        self.at(100.525)
        self.assertEqual(self.m.phase, 'traverse')
        self.assertAlmostEqual(self.m.forward_time, .4)
        result = self.at(100.9)
        self.assertEqual(result.linear.x, 0)
        self.assertEqual(self.m.state, 'CARPET')

    def test_identity_change_does_not_inherit_crossing_permission(self):
        self.prepare('traverse')
        self.at(100)
        self.m.observation['track_id'] = 2
        result = self.m.ring_step(self.now)
        self.assertEqual(result.linear.x, 0)
        self.assertFalse(self.m.blind_allowed)
        self.assertEqual(self.m.state, 'CARPET')


class ContinuousNavigationTest(unittest.TestCase):
    def setUp(self):
        raw = helpers.load('rmtt_mission/config/mission.yaml')
        # A simple local map allows the controller behavior to be isolated.
        raw['map']['bounds'] = dict(x_min_m=-2, x_max_m=2, y_min_m=-2, y_max_m=2)
        raw['map']['obstacles'] = []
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
