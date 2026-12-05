"""Manual workflow regressions: camera/body geometry, ToF height, continuous pass.

These replace flight contracts for the removed roundness votes, identity locks,
blind budgets and IMU/image synchronization. No aircraft or ROS master is used.
"""
import ast
import math
import threading
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np
import rospy
from sensor_msgs.msg import Image

import test_competition as helpers
from rmtt_mission.configuration import perception_settings


class ManualVisionTest(unittest.TestCase):
    def detector(self, pitch=0, yaw=0):
        settings = perception_settings(helpers.load('rmtt_mission/config/mission.yaml'))
        settings['camera_extrinsics']['mount_pitch_down_deg'] = pitch
        angle = math.radians(yaw)
        c, s = math.cos(angle), math.sin(angle)
        settings['camera_extrinsics']['rotation_matrix'] = (
            np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @
            np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])).tolist()
        camera = helpers.camera()
        camera['distortion_coefficients']['data'] = [0] * 5
        return helpers.RingImageDetector(settings, camera)

    def test_real_hough_detects_circle_and_blank_returns_no_measurement(self):
        detector = self.detector()
        image = np.full((720, 960), 180, np.uint8)
        cv2.circle(image, (520, 350), 180, 20, 5)
        found, _ = detector.detect(image, 1)
        self.assertIsNotNone(found)
        self.assertAlmostEqual(found['u'], 520, delta=5)
        self.assertAlmostEqual(found['v'], 350, delta=5)
        self.assertEqual(found['tracking_mode'], 'hough')
        self.assertLess(found['bearing'], 0)  # Camera right -> body right/negative left.
        missing, _ = detector.detect(np.zeros_like(image), 1.125)
        self.assertIsNone(missing)

    def test_detection_matches_original_example_on_same_raw_images(self):
        path = helpers.ROOT.parent / 'legacy/rmtt_tracker/scripts/rmtt_circle_detection.py'
        tree = ast.parse(path.read_text())
        function = next(node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == 'findCircle')
        namespace = {'cv2': cv2, 'np': np, 'pi': math.pi}
        exec(compile(ast.Module(body=[function], type_ignores=[]), str(path), 'exec'), namespace)
        camera = helpers.camera()  # Keep nonzero distortion: detection must still match raw example.
        settings = perception_settings(helpers.load('rmtt_mission/config/mission.yaml'))
        detector = helpers.RingImageDetector(settings, camera)
        blank = np.zeros((720, 960, 3), np.uint8)
        circle = blank.copy()
        cv2.circle(circle, (520, 350), 190, (210, 210, 210), 5)
        scene = cv2.imread(str(helpers.ROOT / 'rmtt_mission/tests/fixtures/checkerboard_ring_scene.png'))
        for stamp, frame in enumerate((blank, circle, scene), 1):
            _, reference = namespace['findCircle'](cv2.resize(frame, (360, 270)))
            # Existing controller receives coordinates in calibration-image pixels.
            detector.width, detector.height = frame.shape[1], frame.shape[0]
            found, debug = detector.detect(frame, float(stamp))
            self.assertEqual(debug.shape[:2], (270, 360))
            if reference[1] == 0:
                self.assertIsNone(found)
            else:
                self.assertIsNotNone(found)
                self.assertAlmostEqual(found['u'] * 360 / detector.width, reference[0][0])
                self.assertAlmostEqual(found['v'] * 270 / detector.height, reference[0][1])
                self.assertAlmostEqual(found['diameter_px'] * 180 / detector.width,
                                       math.sqrt(reference[1] / math.pi))

    def test_hough_tracking_switch_keeps_target_or_selects_largest_independently(self):
        image = np.zeros((720, 960), np.uint8)
        first = np.array([[[100, 110, 40], [250, 110, 30]]], np.float32)
        second = np.array([[[105, 110, 40], [250, 110, 70]]], np.float32)
        for enabled in (True, False):
            with self.subTest(tracking=enabled):
                detector = self.detector()
                detector.enable_tracking = enabled
                with patch('rmtt_perception.image_ring.cv2.HoughCircles', side_effect=[first, second, None]):
                    a, _ = detector.detect(image, 1)
                    b, _ = detector.detect(image, 1.125)
                    missing, _ = detector.detect(image, 1.25)
                self.assertAlmostEqual(a['u'], 100 / .375)
                self.assertAlmostEqual(b['u'], (105 if enabled else 250) / .375)
                self.assertEqual(b['tracking_enabled'], enabled)
                self.assertIsNone(missing)
                if enabled:
                    self.assertEqual(a['track_id'], b['track_id'])
                else:
                    self.assertIsNone(b['track_id'])
                    self.assertIsNone(detector.last)

    def test_manual_hough_on_real_scene_selects_ring_instead_of_chair(self):
        detector = self.detector()
        scene = cv2.imread(str(helpers.ROOT / 'rmtt_mission/tests/fixtures/checkerboard_ring_scene.png'), 0)
        detector.width, detector.height = scene.shape[1], scene.shape[0]
        detector.K = np.array([[scene.shape[1], 0, scene.shape[1] / 2],
                               [0, scene.shape[1], scene.shape[0] / 2], [0, 0, 1]], float)
        detector.map_x, detector.map_y = np.meshgrid(np.arange(scene.shape[1], dtype=np.float32),
                                                    np.arange(scene.shape[0], dtype=np.float32))
        found, _ = detector.detect(scene, 1)
        self.assertIsNotNone(found)
        self.assertAlmostEqual(found['u'], 600, delta=15)
        self.assertAlmostEqual(found['v'], 245, delta=15)

    def test_aim_uses_intrinsics_and_mount_rotation_not_display_center(self):
        for pitch, yaw in ((0, 0), (15, 10), (-10, -8)):
            with self.subTest(pitch=pitch, yaw=yaw):
                detector = self.detector(pitch, yaw)
                aim = detector.aim_pixel()
                self.assertFalse(np.allclose(aim, (480, 360)))
                ray = detector.rotation @ np.linalg.solve(detector.K, [*aim, 1])
                self.assertAlmostEqual(ray[1], 0, places=10)
                self.assertAlmostEqual(ray[2], 0, places=10)
                self.assertGreater(ray[0], 0)
                circles = np.array([[[*(aim * .375), 50]]], dtype=np.float32)
                with patch('rmtt_perception.image_ring.cv2.HoughCircles', return_value=circles):
                    found, _ = detector.detect(np.zeros((720, 960), np.uint8), 1)
                self.assertAlmostEqual(found['bearing'], 0, delta=.003)
                self.assertAlmostEqual(found['elevation'], 0, delta=.003)

    def test_hough_uses_manual_threshold_and_largest_circle_without_extra_score(self):
        detector = self.detector()
        circles = np.array([[[100, 100, 30], [200, 120, 60]]], np.float32)
        with patch('rmtt_perception.image_ring.cv2.HoughCircles', return_value=circles) as hough:
            found, _ = detector.detect(np.zeros((720, 960), np.uint8), 1)
        self.assertEqual(hough.call_args.kwargs['param2'], helpers.load('rmtt_mission/config/mission.yaml')['detection']['hough_threshold'])
        self.assertAlmostEqual(found['u'], 200 / .375, places=3)
        self.assertAlmostEqual(found['diameter_px'], 120 / .375, places=3)
        self.assertNotIn('circle_confidence', found)


class ManualMissionTest(unittest.TestCase):
    def setUp(self):
        helpers.MissionTest.setUp(self)
        # These timed scenarios use a fixed fixture, independent of field tuning.
        self.m.flight['fixed_height_m'] = 1.5
        self.m.flight['search_height_m'] = 1.7
        self.m.visual['alignment_settle_s'] = .35
        self.m.crossing['height_tolerance_m'] = .05
        self.m.crossing['forward_command'] = .14
    airborne = helpers.MissionTest.airborne

    def step(self, stamp, bearing=0, elevation=0, seen=True):
        self.now = rospy.Time.from_sec(stamp)
        self.m.range.header.stamp = self.now
        if self.m.imu is not None:
            self.m.imu.header.stamp = self.now
        self.m.observation = (dict(stamp=self.now.to_sec(), bearing=bearing, elevation=elevation,
                                   roundness=.1, diameter_px=100, track_id=123) if seen else None)
        return self.m.ring_step(self.now)

    def test_horizontal_bearing_controls_lateral_sign_without_altitude_chasing(self):
        for bearing, elevation in ((.1, .5), (-.1, -.5)):
            self.airborne()
            cmd = self.step(100, bearing, elevation)
            self.assertEqual(cmd.linear.x, 0)
            self.assertGreater(cmd.linear.y * bearing, 0)
            self.assertEqual(cmd.linear.z, 0)
            self.assertEqual(cmd.angular.z, 0)

    def test_tighter_horizontal_alignment_requires_full_settle_interval(self):
        self.m.visual['bearing_tolerance_rad'] = .02
        self.m.visual['alignment_settle_s'] = .6
        self.airborne()
        self.step(100, bearing=.025)
        self.assertIsNone(self.m.aligned_since)
        self.step(100.1, bearing=.015)
        self.step(100.5, bearing=.015)
        self.assertEqual(self.m.phase, 'align')
        self.step(100.71, bearing=.015)
        self.assertEqual(self.m.phase, 'descend')

    def test_centered_ring_starts_pass_without_roundness_size_identity_or_frame_votes(self):
        self.airborne()
        self.step(100, elevation=.8)
        cmd = self.step(100.4, elevation=-.8)
        self.assertEqual(self.m.phase, 'descend')
        self.assertEqual(cmd.linear.x, 0)
        self.assertLess(cmd.linear.z, 0)
        self.assertEqual(cmd.linear.y, 0)

    def test_alignment_reset_only_when_current_circle_is_missing_or_off_center(self):
        self.airborne()
        self.step(100)
        self.step(100.2, seen=False)
        self.step(100.3)
        self.assertEqual(self.m.phase, 'align')
        self.step(100.5, bearing=.1)
        self.step(100.6)
        self.assertEqual(self.m.phase, 'align')
        self.step(101)
        self.assertEqual(self.m.phase, 'descend')

    def test_lower_in_place_then_cross_at_1_5_ignoring_circle_from_descent_onward(self):
        self.airborne()
        self.assertEqual(self.m.flight['search_height_m'], 1.7)
        self.assertEqual(self.m.flight['fixed_height_m'], 1.5)
        self.step(100)
        descending = self.step(100.4)
        self.assertEqual(self.m.phase, 'descend')
        self.assertEqual((descending.linear.x, descending.linear.y), (0, 0))
        self.assertLess(descending.linear.z, 0)
        # Neither a missing circle nor a wildly offset one affects descent.
        for stamp, seen, bearing in ((100.5, False, 0), (100.6, True, 1)):
            cmd = self.step(stamp, bearing=bearing, seen=seen)
            self.assertEqual(self.m.phase, 'descend')
            self.assertEqual((cmd.linear.x, cmd.linear.y), (0, 0))
            self.assertLess(cmd.linear.z, 0)
        self.m.range.range = 1.5
        cmd = self.step(101, seen=False)
        self.assertEqual(self.m.phase, 'traverse')
        self.assertEqual(cmd.linear.x, self.m.crossing['forward_command'])
        self.assertEqual(cmd.linear.z, 0)
        self.assertEqual(self.m.phase_since, self.now)
        # Only poses produced after lowering may take over.
        self.assertEqual(self.m.pose_acquire_since, self.now)

    def test_committed_pass_continues_after_ring_leaves_view_beyond_old_blind_budget(self):
        self.airborne('traverse')
        for stamp in (100, 102, 104, 106):
            cmd = self.step(stamp, seen=False)
            self.assertEqual(self.m.state, 'RING')
            self.assertEqual(cmd.linear.x, self.m.crossing['forward_command'])
        for stamp in (107.1, 112, 130):
            cmd = self.step(stamp, seen=False)
            self.assertEqual((self.m.state, self.m.phase), ('RING', 'traverse'))
            self.assertEqual(cmd.linear.x, self.m.crossing['forward_command'])

    def test_committed_pass_is_not_interrupted_by_new_target_or_large_image_offset(self):
        self.airborne('traverse')
        cmd = self.step(100, bearing=1, elevation=1)
        self.assertEqual(cmd.linear.x, self.m.crossing['forward_command'])
        self.assertEqual(cmd.linear.y, 0)
        self.assertEqual(cmd.linear.z, 0)

    def test_crossing_vertical_rc_stays_zero_despite_tof_and_image_offsets(self):
        self.airborne('traverse')
        for error, elevation in ((.3, -.8), (-.3, .8)):
            self.m.range.range = self.m.flight['fixed_height_m'] - error
            cmd = self.step(100, elevation=elevation)
            self.assertEqual(cmd.linear.z, 0)
            self.assertEqual(cmd.linear.x, self.m.crossing['forward_command'])

    def test_lowering_never_climbs_back_when_below_crossing_target(self):
        self.airborne('descend')
        self.m.range.range = 1.4
        cmd = self.step(100, seen=False)
        self.assertEqual(self.m.phase, 'traverse')
        self.assertEqual(cmd.linear.z, 0)
        self.assertGreater(cmd.linear.x, 0)

    def test_real_forward_output_matches_example_and_stays_level(self):
        self.airborne('traverse')
        self.assertEqual(self.m.flight['driver_forward_sign'], 1)
        self.m.range.range = 1.4
        self.m.observation = None
        self.m.tick(None)
        actual = self.m.velocity_pub.publish.call_args.args[0]
        self.assertAlmostEqual(actual.linear.x, self.m.crossing['forward_command'])
        self.assertEqual(actual.linear.z, 0)

    def test_forward_until_pose_does_not_resume_height_correction(self):
        self.airborne('traverse')
        self.m.range.range = 1.4
        command = self.step(130, seen=False)
        self.assertEqual((self.m.state, self.m.phase), ('RING', 'traverse'))
        self.assertEqual(command.linear.x, self.m.crossing['forward_command'])
        self.assertEqual(command.linear.z, 0)

    def test_no_imu_is_needed_for_image_processing_or_nonfixed_heading_pass(self):
        self.airborne()
        self.m.imu = None
        self.step(100)
        cmd = self.step(100.4)
        self.assertEqual(self.m.phase, 'descend')
        self.assertEqual(cmd.linear.x, 0)
        m = self.m
        m.image_lock = threading.Lock()
        m.last_image_processed = 0
        m.bridge, m.detector, m.debug_pub, m.feature_pub = Mock(), Mock(), Mock(), Mock()
        m.debug_pub.get_num_connections.return_value = 0
        m.detector.detect.return_value = (dict(stamp=100.4, bearing=0), None)
        message = Image()
        message.header.stamp = self.now
        m.process_image(message)
        m.detector.detect.assert_called_once()
        self.assertIsNotNone(m.observation)

    def test_missing_tof_holds_without_auto_landing(self):
        self.airborne('traverse')
        self.m.range.header.stamp = rospy.Time(1)
        cmd = self.m.ring_step(self.now)
        self.assertEqual((cmd.linear.x, cmd.linear.z), (0, 0))
        self.assertEqual(self.m.state, 'RING')
        self.m.land_pub.publish.assert_not_called()

    def test_rising_shows_raw_image_without_detecting_or_updating_tracker(self):
        self.airborne('height')
        m = self.m
        m.last_image_processed = 0
        m.bridge, m.debug_pub, m.feature_pub = Mock(), Mock(), Mock()
        bgr = np.zeros((720, 960, 3), np.uint8)
        m.bridge.imgmsg_to_cv2.return_value = bgr
        m.debug_pub.get_num_connections.return_value = 1
        m.observation = dict(stamp=99, bearing=.5)
        message = Image()
        message.header.stamp = self.now
        m.process_image(message)
        m.detector.detect.assert_not_called()
        m.detector.reset.assert_not_called()
        self.assertIsNone(m.observation)
        self.assertIs(m.bridge.cv2_to_imgmsg.call_args.args[0], bgr)
        m.debug_pub.publish.assert_called_once()

    def test_search_entry_resets_old_target_and_only_detects_post_entry_image(self):
        self.airborne('height')
        self.m.range.range = 1.60
        for t in (100, 100.2, 100.4):
            self.step(t, seen=False)
        self.m.observation = dict(stamp=100, bearing=.5)
        self.m.pending_image = Image()
        self.step(100.6, seen=False)
        m = self.m
        self.assertEqual(m.phase, 'search')
        m.detector.reset.assert_called_once()
        self.assertIsNone(m.observation)
        self.assertIsNone(m.pending_image)
        m.last_image_processed = 0
        m.bridge, m.debug_pub, m.feature_pub = Mock(), Mock(), Mock()
        m.debug_pub.get_num_connections.return_value = 0
        message = Image()
        message.header.stamp = rospy.Time.from_sec(100.5)
        m.process_image(message)
        m.detector.detect.assert_not_called()
        self.now = rospy.Time.from_sec(100.8)
        message.header.stamp = self.now
        m.detector.detect.return_value = (dict(stamp=100.8, bearing=0), None)
        m.process_image(message)
        m.detector.detect.assert_called_once()
        self.assertIsNotNone(m.observation)

    def test_fixed_vertical_commands_do_not_shrink_near_height_threshold(self):
        self.airborne('height')
        for height in (0.8, 1.50, 1.54):
            self.m.range.range = height
            command = self.step(100, seen=False)
            self.assertEqual(command.linear.z, 0.20)
        self.m.range.range = 1.60
        self.assertEqual(self.step(100.1, seen=False).linear.z, 0)
        self.airborne('descend')
        for height in (1.70, 1.60, 1.56):
            self.m.range.range = height
            command = self.step(100, seen=False)
            self.assertEqual(command.linear.z, -0.12)
            self.assertEqual(command.linear.x, 0)
        self.m.range.range = 1.54
        command = self.step(100.1, seen=False)
        self.assertEqual(self.m.phase, 'traverse')
        self.assertEqual(command.linear.z, 0)
        self.assertEqual(command.linear.x, self.m.crossing['forward_command'])

    def test_search_and_alignment_do_not_restart_rising_after_height_acquired(self):
        self.airborne('search')
        self.m.range.range = 1.60
        command = self.step(100, bearing=.1)
        self.assertEqual(self.m.phase, 'align')
        self.assertEqual(command.linear.z, 0)
        self.m.range.range = 1.40
        command = self.step(100.2, seen=False)
        self.assertEqual(self.m.phase, 'search')
        self.assertEqual(command.linear.z, 0)

    def test_search_height_accepts_stable_tof_0_1_m_below_target(self):
        self.airborne('height')
        self.m.imu = None
        self.m.range.range = 1.60
        for t in (100, 100.2, 100.4):
            self.step(t, seen=False)
            self.assertEqual(self.m.phase, 'height')
        self.step(100.6, seen=False)
        self.assertEqual(self.m.phase, 'search')

    def test_search_height_waits_when_moving_or_outside_band(self):
        self.airborne('height')
        for t, height in ((100, 1.55), (100.2, 1.60), (100.4, 1.67), (100.6, 1.73)):
            self.m.range.range = height
            self.step(t, seen=False)
            self.assertEqual(self.m.phase, 'height')
        self.m.range.range = 1.50
        self.step(101, seen=False)
        self.assertFalse(self.m.height_samples)
        self.assertEqual(self.m.phase, 'height')

    def test_repeated_tof_does_not_count_as_stable_height_history(self):
        self.airborne('height')
        self.m.range.range = 1.60
        self.m.ring_step(self.now)
        self.now = rospy.Time.from_sec(100.3)
        self.m.ring_step(self.now)
        self.assertEqual(self.m.phase, 'height')
        self.assertEqual(len(self.m.height_samples), 1)

    def test_wider_search_height_band_does_not_skip_lowering(self):
        self.airborne('descend')
        self.m.range.range = 1.60
        command = self.step(100, seen=False)
        self.assertEqual(self.m.phase, 'descend')
        self.assertEqual(command.linear.x, 0)
        self.assertLess(command.linear.z, 0)

    def test_start_needs_no_imu_nav_heartbeat_site_confirmation_or_preplanned_route(self):
        self.m.imu = self.m.nav = None
        self.m.cfg['system']['site_configured'] = False
        self.m.make_planner.return_value.plan.side_effect = ValueError('not needed at takeoff')
        response = self.m.start(None)
        self.assertTrue(response.success, response.message)
        self.m.takeoff_pub.publish.assert_called_once()

    def test_long_search_gap_does_not_force_landing(self):
        self.airborne()
        self.m.seen_ring = True
        self.m.last_seen = rospy.Time(1)
        cmd = self.step(100, seen=False)
        self.assertEqual(self.m.state, 'RING')
        self.assertNotEqual(cmd.angular.z, 0)
        self.m.land_pub.publish.assert_not_called()


if __name__ == '__main__':
    unittest.main()
