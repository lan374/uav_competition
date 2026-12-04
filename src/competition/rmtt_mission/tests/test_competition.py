"""Image geometry and two-stage mission regression tests; no aircraft/ROS master."""
import copy
import math
import sys
import threading
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import cv2
import numpy as np
import rospy
import yaml
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image, Imu, Range
from rmtt_navigation.msg import NavigationCommand, NavigationStatus
from rmtt_navigation.planner import Planner
from rmtt_mission.configuration import resolve_settings, perception_settings
from rmtt_mission.visual_servo import VisualServo, validate_competition_settings
from rmtt_perception.image_ring import RingImageDetector

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'rmtt_mission/scripts'))
from competition_node import CompetitionMission
sys.path.insert(0, str(ROOT / 'rmtt_navigation/scripts'))
from navigation_node import Navigation


def load(relative):
    if relative == 'rmtt_mission/config/mission.yaml':
        return resolve_settings(yaml.safe_load((ROOT / relative).read_text()))
    if relative == 'rmtt_perception/config/perception.yaml':
        return perception_settings(load('rmtt_mission/config/mission.yaml'))
    if relative == 'rmtt_navigation/config/controller.yaml':
        return load('rmtt_mission/config/mission.yaml')['navigation']
    return yaml.safe_load((ROOT / relative).read_text())


def camera():
    return dict(image_width=960, image_height=720, distortion_model='plumb_bob',
                camera_matrix={'data': [929.562627, 0, 487.474037, 0, 928.604856, 363.165223, 0, 0, 1]},
                distortion_coefficients={'data': [-0.016272, 0.093492, 0.000093, 0.002999, 0]})


class RingImageTest(unittest.TestCase):
    def setUp(self):
        self.calibration = camera()
        self.detector = RingImageDetector(load('rmtt_perception/config/perception.yaml'), self.calibration)

    def image(self, yaw=0.0, center=(0.0, 0.0, 2.0), tilt=None, ring_color=(0, 0, 255), background=0):
        image = np.full((720, 960, 3), background, np.uint8)
        theta = np.linspace(0, 2 * math.pi, 500)
        tangent = np.array([math.cos(yaw), 0, -math.sin(yaw)])
        vertical = np.array([0, 1, 0])
        for radius, color in ((0.43, ring_color), (0.40, (background,) * 3)):
            points = np.asarray(center) + radius * (np.cos(theta)[:, None] * tangent + np.sin(theta)[:, None] * vertical)
            if tilt is not None:
                points = (tilt.T @ points.T).T
            pixels = cv2.projectPoints(points, np.zeros(3), np.zeros(3),
                                       np.array(self.calibration['camera_matrix']['data']).reshape(3, 3),
                                       np.array(self.calibration['distortion_coefficients']['data']))[0]
            cv2.fillPoly(image, [np.rint(pixels[:, 0]).astype(np.int32)], color)
        return image

    def test_gray_detection_is_independent_of_hue_and_polarity(self):
        for color, background in [((255, 0, 0), 0), ((0, 255, 0), 0),
                                  ((0, 0, 255), 0), ((255, 255, 255), 0),
                                  ((0, 0, 0), 220), ((90, 90, 90), 140)]:
            with self.subTest(color=color, background=background):
                self.detector.reset()
                result, _ = self.detector.detect(self.image(ring_color=color, background=background), 1.0)
                self.assertIsNotNone(result)
                self.assertNotIn('forward_m', result)
                self.assertIn('elevation', result)

    def test_single_circle_outline_does_not_require_a_hollow_ring(self):
        image = np.zeros((720, 960, 3), np.uint8)
        cv2.circle(image, (480, 360), 180, (255, 255, 255), -1)
        result, _ = self.detector.detect(image, 1.0)
        self.assertIsNotNone(result)
        self.assertAlmostEqual(result['u'], 480, delta=3)

    def test_thin_ellipse_outline_needs_no_inner_outer_pair(self):
        image = np.zeros((720, 960, 3), np.uint8)
        cv2.ellipse(image, (480, 360), (160, 210), 15, 0, 360, (220, 220, 220), 3)
        result, _ = self.detector.detect(image, 1.0)
        self.assertIsNotNone(result)
        self.assertAlmostEqual(result['u'], 480, delta=5)

    def test_real_checkerboard_frame_and_exposure_changes(self):
        # This is a crop of the user's already rectified debug display, not raw
        # calibrated imagery. Test pixel geometry only, without remapping/range.
        scene = cv2.imread(str(ROOT / 'rmtt_mission/tests/fixtures/checkerboard_ring_scene.png'),
                           cv2.IMREAD_GRAYSCALE)
        self.assertIsNotNone(scene)
        variants = [scene]
        for exposure in (0.65, 1.0, 1.25):
            for blur in (1, 3):
                frame = cv2.convertScaleAbs(scene, alpha=exposure, beta=5)
                variants.append(cv2.GaussianBlur(frame, (blur, blur), 0))
        for index, frame in enumerate(variants):
            with self.subTest(variant=index):
                rings, _ = self.detector.gray_rings(frame)
                self.assertEqual(len(rings), 1)
                center, axes, _ = rings[0]['ellipse']
                self.assertAlmostEqual(center[0], 600, delta=15)
                self.assertAlmostEqual(center[1], 245, delta=15)
                self.assertGreater(max(axes), 300)
                self.assertLess(max(axes), 460)

    def test_wide_ring_frame_does_not_need_configured_physical_ratio(self):
        image = np.zeros((720, 960, 3), np.uint8)
        cv2.circle(image, (480, 360), 200, (220, 220, 220), -1)
        cv2.circle(image, (480, 360), 150, (0, 0, 0), -1)
        result, _ = self.detector.detect(image, 1.0)
        self.assertIsNotNone(result)
        self.assertAlmostEqual(result['u'], 480, delta=3)

    def test_dark_wide_ring_on_bright_background(self):
        image = np.full((720, 960, 3), 220, np.uint8)
        cv2.circle(image, (480, 360), 200, (10, 10, 10), -1)
        cv2.circle(image, (480, 360), 150, (220, 220, 220), -1)
        result, _ = self.detector.detect(image, 1.0)
        self.assertIsNotNone(result)

    def test_square_code_patterns_are_not_rings(self):
        scene = cv2.imread(str(ROOT / 'rmtt_mission/tests/fixtures/checkerboard_ring_scene.png'), 0)
        actual_marker = scene[387:449, 556:626]
        modules = np.random.RandomState(12).randint(0, 2, (25, 25)).astype(np.uint8) * 255
        for row, col in ((0, 0), (0, 18), (18, 0)):
            modules[row:row + 7, col:col + 7] = 0
            modules[row + 1:row + 6, col + 1:col + 6] = 255
            modules[row + 2:row + 5, col + 2:col + 5] = 0
        qr_pattern = cv2.copyMakeBorder(modules, 2, 2, 2, 2, cv2.BORDER_CONSTANT, value=255)
        for marker in (actual_marker, qr_pattern):
            for size in (80, 160, 280):
                for angle in (0, 25, 45):
                    with self.subTest(size=size, angle=angle, actual=marker is actual_marker):
                        frame = np.full((720, 960), 180, np.uint8)
                        half = size // 2
                        frame[360 - half:360 + half, 480 - half:480 + half] = cv2.resize(
                            marker, (size, size), interpolation=cv2.INTER_NEAREST)
                        frame = cv2.warpAffine(frame, cv2.getRotationMatrix2D((480, 360), angle, 1),
                                               (960, 720), borderValue=180)
                        self.detector.reset()
                        observation, _ = self.detector.detect(frame, 1.0)
                        self.assertIsNone(observation)

    def test_ring_is_not_confused_by_a_nearby_square_marker(self):
        frame = self.image(ring_color=(220, 220, 220))
        scene = cv2.imread(str(ROOT / 'rmtt_mission/tests/fixtures/checkerboard_ring_scene.png'))
        frame[20:220, 20:220] = cv2.resize(scene[387:449, 556:626], (200, 200))
        observation, _ = self.detector.detect(frame, 1.0)
        self.assertIsNotNone(observation)
        self.assertAlmostEqual(observation['u'], 487, delta=5)

    def test_native_grayscale_input(self):
        gray = cv2.cvtColor(self.image(ring_color=(255, 255, 255)), cv2.COLOR_BGR2GRAY)
        result, _ = self.detector.detect(gray, 1.0)
        self.assertIsNotNone(result)

    def test_standing_ring_with_attached_support(self):
        image = self.image(ring_color=(220, 220, 220))
        cv2.rectangle(image, (482, 560), (492, 715), (220, 220, 220), -1)
        result, _ = self.detector.detect(image, 1.0)
        self.assertIsNotNone(result)

    def test_frontal_and_oblique_roundness(self):
        frontal, _ = self.detector.detect(self.image(), 1.0)
        self.detector.reset()
        oblique, _ = self.detector.detect(self.image(yaw=0.65), 2.0)
        self.assertIsNotNone(frontal)
        self.assertIsNotNone(oblique)
        self.assertGreater(frontal['roundness'], 0.98)
        self.assertLess(oblique['roundness'], 0.85)

    def test_image_signs_and_height(self):
        ring, _ = self.detector.detect(self.image(center=(0.20, -0.10, 2.0)), 1.0)
        self.assertLess(ring['bearing'], 0)  # image right -> body right
        self.assertGreater(ring['elevation'], 0)

    def test_tilt_compensation(self):
        a = 0.14
        camera_tilt = np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])
        body_tilt = self.detector.rotation @ camera_tilt @ self.detector.rotation.T
        result, _ = self.detector.detect(self.image(tilt=camera_tilt), 1.0, body_tilt)
        self.assertIsNotNone(result)
        self.assertGreater(result['roundness'], 0.98)
        self.assertAlmostEqual(result['bearing'], 0.0, delta=0.01)

    def test_clipped_and_blank_images_rejected(self):
        result, _ = self.detector.detect(self.image(center=(0.8, 0, 1.0)), 1.0)
        self.assertIsNone(result)
        result, _ = self.detector.detect(np.zeros((720, 960, 3), np.uint8), 2.0)
        self.assertIsNone(result)

    def test_resolution_mismatch_rejected(self):
        with self.assertRaisesRegex(ValueError, 'resolution'):
            self.detector.detect(np.zeros((480, 640, 3), np.uint8), 1)

    def test_two_circles_selects_an_observed_target_instead_of_averaging(self):
        first = self.image(center=(-0.7, 0, 2.5))
        second = self.image(center=(0.7, 0, 2.5))
        result, _ = self.detector.detect(cv2.bitwise_or(first, second), 1.0)
        self.assertIsNotNone(result)
        self.assertTrue(result['u'] < 300 or result['u'] > 650)


class VisualServoTest(unittest.TestCase):
    def setUp(self):
        self.config = load('rmtt_mission/config/mission.yaml')['visual_servo']
        self.config.update(sample_frames=2, aligned_frames=3, alignment_settle_s=0.15, settle_s=0.1, probe_duration_s=0.2)
        self.servo = VisualServo(self.config)

    def observation(self, stamp, **values):
        result = dict(stamp=stamp, roundness=0.8, bearing=0.0, elevation=0.0, diameter_px=300.0)
        result.update(values)
        return result

    def step(self, t, **values):
        return self.servo.step(t, self.observation(t, **values), 0.0)

    def test_probe_reverses_when_roundness_decreases(self):
        self.step(1.0)
        self.assertGreater(self.step(1.1)[1], 0)
        self.assertGreater(self.step(1.2)[1], 0)
        self.step(1.4)
        self.step(1.6)
        self.step(1.7, roundness=0.77)
        self.assertLess(self.step(1.8, roundness=0.77)[1], 0)

    def test_commit_requires_unique_stable_frames(self):
        o = self.observation(1.0, roundness=0.99)
        for _ in range(20):
            result = self.servo.step(1.0, o, 0)
        self.assertEqual(self.servo.aligned, 1)
        self.assertEqual(result[0], 0)
        self.step(1.1, roundness=0.99)
        command = self.step(1.2, roundness=0.99)
        self.assertEqual(command[0], 0)
        self.assertTrue(command[3])

    def test_yaw_centers_without_sideways_probe_until_centered(self):
        result = self.step(1.0, bearing=0.15)
        self.assertGreater(result[2], 0)
        self.assertEqual(result[:2], (0, 0))

    def test_stale_lost_and_future_images_stop_motion(self):
        for stamp in (0.0, 2.0):
            result = self.servo.step(1.0, self.observation(stamp), 0)
            self.assertEqual(result, (0, 0, 0, False))
        self.assertEqual(self.servo.step(1, None, 0), (0, 0, 0, False))

    def test_fixed_yaw_uses_lateral_image_feedback(self):
        self.servo = VisualServo(self.config, True, 0.4)
        result = self.servo.step(1, self.observation(1, bearing=-0.1), 0.1)
        self.assertLess(result[1], 0)
        self.assertGreater(result[2], 0)
        self.assertEqual(result[0], 0)
        self.assertFalse(result[3])

    def test_cross_ready_at_any_apparent_size_without_depth(self):
        for i in range(3):
            result = self.step(1 + i * 0.1, roundness=0.99, diameter_px=150)
        self.assertTrue(result[3])
        self.assertFalse(self.step(1.3, roundness=0.8, diameter_px=150)[3])

    def test_vertical_image_offset_does_not_block_planar_alignment(self):
        for fixed in (False, True):
            servo = VisualServo(self.config, fixed, 0.0)
            for i in range(3):
                observation = self.observation(1 + i * 0.2, elevation=0.3, roundness=0.99)
                result = servo.step(1 + i * 0.2, observation, 0.0)
            self.assertTrue(result[3])

    def test_planar_servo_does_not_require_vertical_measurements(self):
        for i in range(3):
            observation = self.observation(1 + i * 0.2, roundness=0.99)
            observation.pop('elevation')
            result = self.servo.step(1 + i * 0.2, observation, 0.0)
        self.assertTrue(result[3])

    def test_probe_budget_is_bounded(self):
        self.config['max_probe_time_s'] = 0.15
        self.servo = VisualServo(self.config)
        self.step(1.0)
        self.step(1.1)
        with self.assertRaisesRegex(ValueError, 'budget'):
            self.step(1.4)

    def test_planar_feedback_converges_from_both_sides_in_both_modes(self):
        # Ideal planar plant with known command response: this verifies the
        # feedback directions and state logic, not the real drone dynamics.
        cfg = load('rmtt_mission/config/mission.yaml')['visual_servo']
        for fixed in (False, True):
            for initial_y in (-0.7, 0.7):
                with self.subTest(fixed=fixed, initial_y=initial_y):
                    x, y = -2.0, initial_y
                    yaw = math.atan2(-y, -x)
                    initial_yaw = yaw
                    servo = VisualServo(cfg, fixed, -initial_yaw)
                    ready = False
                    for tick in range(2400):
                        now = 1 + tick * 0.05
                        if tick % 3 == 0:
                            dx, dy = -x, -y
                            forward = math.cos(yaw) * dx + math.sin(yaw) * dy
                            left = -math.sin(yaw) * dx + math.cos(yaw) * dy
                            obs = self.observation(now, roundness=abs(dx / math.hypot(dx, dy)),
                                                   bearing=math.atan2(left, forward), diameter_px=600 / forward)
                        vx, vy, rate, ready = servo.step(now, obs, yaw - initial_yaw)
                        if ready:
                            break
                        x += (math.cos(yaw) * vx - math.sin(yaw) * vy) * 0.05
                        y += (math.sin(yaw) * vx + math.cos(yaw) * vy) * 0.05
                        yaw += rate * 0.05
                    self.assertTrue(ready)
                    if not fixed:
                        self.assertGreaterEqual(obs['roundness'], cfg['roundness_threshold'])
                    self.assertLess(abs(obs['bearing']), cfg['bearing_tolerance_rad'])

    def test_target_jump_resets_alignment(self):
        self.step(1.0, roundness=0.99)
        result = self.step(1.1, roundness=0.99, bearing=0.5)
        self.assertEqual(result, (0, 0, 0, False))
        self.assertEqual(self.servo.aligned, 0)

    def test_fixed_yaw_does_not_wait_for_ellipse_roundness(self):
        self.servo = VisualServo(self.config, True, 0.0)
        for i in range(3):
            result = self.servo.step(1 + i * 0.2,
                                     self.observation(1 + i * 0.2, roundness=0.90), 0.0)
        self.assertTrue(result[3])
        self.assertEqual(result[0], 0)

    def test_fixed_yaw_still_requires_correct_heading(self):
        self.servo = VisualServo(self.config, True, 0.0)
        for i in range(5):
            result = self.servo.step(1 + i * 0.2,
                                     self.observation(1 + i * 0.2, roundness=0.99), 0.2)
        self.assertFalse(result[3])
        self.assertLess(result[2], 0)

    def test_previous_flight_offsets_no_longer_allow_crossing(self):
        cfg = load('rmtt_mission/config/mission.yaml')['visual_servo']
        servo = VisualServo(cfg, True, 0.0)
        for i in range(5):
            now = 1 + 0.2 * i
            result = servo.step(now, self.observation(now, bearing=math.radians(1.5),
                                                     roundness=0.92), math.radians(2.0))
        self.assertFalse(result[3])
        self.assertGreater(result[1], 0)

    def test_centered_vehicle_stops_lateral_motion_and_waits_for_fresh_stable_frames(self):
        cfg = load('rmtt_mission/config/mission.yaml')['visual_servo']
        servo = VisualServo(cfg, True, 0.0)
        obs = self.observation(2.0, bearing=0.01, roundness=0.92)
        result = servo.step(2.0, obs, 0.0)
        self.assertEqual(result[1], 0)
        self.assertFalse(result[3])
        for now in (2.1, 2.3, 2.5):
            self.assertFalse(servo.step(now, obs, 0.0)[3])
        self.assertFalse(servo.step(2.6, self.observation(2.6, bearing=0.01), 0)[3])
        self.assertTrue(servo.step(2.8, self.observation(2.8, bearing=0.01), 0)[3])

    def test_short_pause_retains_alignment_but_new_bad_frame_resets_it(self):
        self.step(1.0, roundness=0.99)
        self.servo.pause()
        self.step(1.4, roundness=0.99)
        self.servo.pause()
        result = self.step(1.8, roundness=0.99)
        self.assertFalse(result[3])
        self.assertTrue(self.step(2.0, roundness=0.99)[3])
        self.assertFalse(self.step(2.2, bearing=0.1, roundness=0.99)[3])


class MissionTest(unittest.TestCase):
    def setUp(self):
        self.now = rospy.Time(100)
        p = patch('competition_node.rospy.Time.now', side_effect=lambda: self.now)
        p.start()
        self.addCleanup(p.stop)
        for name in ('loginfo', 'loginfo_throttle', 'logerr', 'logwarn_throttle'):
            p = patch('competition_node.rospy.' + name)
            p.start()
            self.addCleanup(p.stop)
        m = CompetitionMission.__new__(CompetitionMission)
        self.m = m
        m.cfg = load('rmtt_mission/config/mission.yaml')
        m.cfg['enable_flight'] = True
        m.cfg['system']['site_configured'] = True
        m.cfg['crossing']['duration_s'] = 8.0
        m.takeoff = m.cfg['takeoff']
        m.height_samples = __import__('collections').deque(maxlen=3)
        m.last_height_stamp = None
        m.target_lock_count, m.target_lock_stamp = 0, None
        m.visual, m.flight, m.validation = m.cfg['visual_servo'], m.cfg['flight'], m.cfg['validation']
        m.crossing, m.carpet = m.cfg['crossing'], m.cfg['carpet_navigation']
        m.servo = VisualServo(m.visual)
        m.state, m.phase, m.reason = 'IDLE', '', ''
        m.lock, m.sensor_lock = threading.RLock(), threading.RLock()
        m.imu_history = []
        m.imu = Imu()
        m.imu.header.stamp = self.now
        m.imu.orientation.w = 1
        m.range = Range()
        m.range.header.stamp = self.now
        m.range.range = 0.1
        m.range.max_range = 10
        m.pose = None
        m.image_stamp = self.now
        m.image_reason = ''
        m.nav = NavigationStatus()
        m.nav.header.stamp = self.now
        m.route, m.nav_active = 0, False
        m.command, m.observation = None, None
        m.stable_poses = 0
        m.flight_owned = False
        for name in ('velocity_pub', 'takeoff_pub', 'land_pub', 'cancel_pub', 'path_pub', 'status_pub', 'preview_pub'):
            setattr(m, name, Mock())
        for pub in (m.velocity_pub, m.takeoff_pub, m.land_pub):
            pub.get_num_connections.return_value = 1
        m.make_planner = Mock()
        m.make_planner.return_value.clear.return_value = True
        m.planner = m.make_planner.return_value
        navigation = load('rmtt_navigation/config/controller.yaml')
        m.limits = navigation['controller']['command_limit']
        p = patch('competition_node.rospy.get_param', return_value=navigation)
        p.start()
        self.addCleanup(p.stop)

    def airborne(self, phase='search'):
        m = self.m
        m.flight_owned = True
        m.state, m.phase = 'RING', phase
        m.stage_since = m.phase_since = rospy.Time(99)
        m.range.range = m.flight['fixed_height_m']
        m.initial_yaw = m.commit_yaw = 0.0
        m.seen_ring, m.last_seen = False, None
        m.height_since = None
        m.target_track_id = None
        m.forward_since = m.pose_acquire_since = None
        m.forward_time = m.blind_time = 0.0
        m.motion_stamp = None
        m.was_forward = m.was_blind = False
        m.blind_allowed = phase == 'traverse'
        if phase == 'traverse':
            m.forward_since = m.pose_acquire_since = m.phase_since
            m.last_seen = m.phase_since

    def test_start_has_no_pose_requirement(self):
        self.assertIsNone(self.m.pose)
        result = self.m.start(None)
        self.assertTrue(result.success, result.message)
        self.m.takeoff_pub.publish.assert_called_once()
        self.assertEqual((self.m.state, self.m.phase), ('RING', 'takeoff_wait'))

    def test_timed_crossing_does_not_require_speed_calibration(self):
        self.assertNotIn('calibrated', self.m.crossing)
        self.assertNotIn('minimum_speed_m_s', self.m.crossing)
        result = self.m.start(None)
        self.assertTrue(result.success, result.message)

    def test_alignment_starts_timed_crossing_immediately_without_depth(self):
        self.airborne()
        self.m.observation = dict(stamp=self.now.to_sec(), bearing=0, elevation=0,
                                  roundness=0.9, diameter_px=200)
        self.m.target_lock_count = self.m.visual['target_lock_frames']
        self.m.target_lock_stamp = self.now.to_sec()
        self.m.servo.step = Mock(return_value=(0, 0.03, 0.01, True))
        command = self.m.ring_step(self.now)
        self.assertEqual(self.m.phase, 'traverse')
        self.assertEqual(command.linear.x, self.m.crossing['forward_command'])
        self.assertEqual(command.linear.y, 0)
        self.assertEqual(command.angular.z, 0)

    def test_independent_height_correction_does_not_block_planar_crossing(self):
        self.airborne()
        self.m.range.range = self.m.flight['fixed_height_m'] + 0.25
        self.m.observation = dict(stamp=self.now.to_sec(), bearing=0, elevation=0.3,
                                  roundness=0.99, diameter_px=200)
        self.m.target_lock_count = self.m.visual['target_lock_frames']
        self.m.target_lock_stamp = self.now.to_sec()
        self.m.servo.step = Mock(return_value=(0, 0, 0, True))
        command = self.m.ring_step(self.now)
        self.assertEqual(self.m.phase, 'traverse')
        self.assertEqual(command.linear.x, self.m.crossing['forward_command'])
        self.assertLess(command.linear.z, 0)

    def test_logged_offset_now_waits_for_real_horizontal_centering(self):
        # Reproduce the logged -1.9 degree bearing / +9.4 degree elevation,
        # supplying fresh frames as expected after removing subscriber backlog.
        self.airborne()
        self.m.servo = VisualServo(self.m.visual, True, 0.0)
        total = self.m.visual['target_lock_frames'] + self.m.visual['aligned_frames'] - 1
        for i in range(total):
            self.now = rospy.Time.from_sec(100 + 0.4 * i)
            self.m.range.header.stamp = self.m.imu.header.stamp = self.now
            self.m.observation = dict(stamp=self.now.to_sec() - 0.35,
                                      bearing=math.radians(-1.9), elevation=math.radians(9.4),
                                      roundness=0.945, diameter_px=300)
            command = self.m.ring_step(self.now)
        self.assertNotEqual(self.m.phase, 'traverse')
        for i in range(total):
            self.now = rospy.Time.from_sec(102 + 0.4 * i)
            self.m.range.header.stamp = self.m.imu.header.stamp = self.now
            self.m.observation = dict(stamp=self.now.to_sec() - 0.35,
                                      bearing=math.radians(-0.4), elevation=math.radians(9.4),
                                      roundness=0.945, diameter_px=300)
            command = self.m.ring_step(self.now)
        self.assertEqual(self.m.phase, 'traverse')
        self.assertGreater(command.linear.x, 0)
        self.assertLess(command.linear.x, self.m.crossing['forward_command'])

    def test_slow_processing_keeps_accepting_newest_frame_and_drops_backlog(self):
        m = self.m
        m.pending_image = None
        messages = [Image() for _ in range(3)]
        for i, msg in enumerate(messages):
            msg.header.stamp = rospy.Time.from_sec(100 + i * 0.1)
        started, finish = threading.Event(), threading.Event()
        def slow_process(msg):
            started.set()
            finish.wait(2)
        m.process_image = Mock(side_effect=slow_process)
        m.on_image(messages[0])
        worker = threading.Thread(target=m.process_latest_image, args=(None,))
        worker.start()
        try:
            self.assertTrue(started.wait(1))
            m.on_image(messages[1])
            m.on_image(messages[2])
            self.assertIs(m.pending_image, messages[2])
        finally:
            finish.set()
            worker.join(2)
        self.assertFalse(worker.is_alive())
        m.process_image.side_effect = None
        m.process_latest_image(None)
        self.assertEqual([call.args[0] for call in m.process_image.call_args_list],
                         [messages[0], messages[2]])

    def test_image_expiring_during_processing_is_reported_as_expired(self):
        m = self.m
        m.image_lock = threading.Lock()
        m.last_image_processed = 0
        m.imu_history = [m.imu]
        m.bridge, m.detector, m.debug_pub, m.feature_pub = Mock(), Mock(), Mock(), Mock()
        m.debug_pub.get_num_connections.return_value = 0
        msg = Image()
        msg.header.stamp = self.now
        def slow_detect(*args):
            self.now = rospy.Time.from_sec(100.9)
            return dict(stamp=100, bearing=0, roundness=0.99, diameter_px=200), None
        m.detector.detect.side_effect = slow_detect
        m.process_image(msg)
        self.assertIsNone(m.observation)
        self.assertIn('Processed image expired', m.image_reason)
        diagnostic = __import__('json').loads(m.feature_pub.publish.call_args[0][0].data)
        self.assertFalse(diagnostic['detected'])

    def test_height_acquisition_switches_to_search_in_point_three_seconds(self):
        self.airborne('height')
        with patch('competition_node.rospy.loginfo_throttle'):
            for i in range(7):
                self.now = rospy.Time.from_sec(100 + i * 0.1)
                self.m.range.header.stamp = self.now
                self.m.imu.header.stamp = self.now
                self.m.image_stamp = self.now
                self.m.range.range = self.m.flight['fixed_height_m'] - 0.02
                command = self.m.ring_step(self.now)
                if self.m.phase == 'search':
                    break
        self.assertEqual(self.m.phase, 'search')
        self.assertLessEqual((self.now - rospy.Time(100)).to_sec(), 0.6)
        self.assertGreater(command.angular.z, 0)

    def test_height_timeout_reports_actual_target_and_measured_height(self):
        self.airborne('height')
        self.m.phase_since = rospy.Time(60)
        self.m.tick(None)
        self.assertEqual(self.m.state, 'LAND')
        self.assertIn('Height acquisition timed out', self.m.reason)
        self.assertIn('target=%.2f' % self.m.flight['fixed_height_m'], self.m.reason)
        self.assertIn('ToF=', self.m.reason)

    def test_height_stage_can_use_faster_vertical_limit(self):
        self.airborne('height')
        self.m.range.range = 0.8
        with patch('competition_node.rospy.loginfo_throttle'):
            self.m.tick(None)
        command = self.m.velocity_pub.publish.call_args[0][0]
        self.assertAlmostEqual(command.linear.z, 0.20)

    def test_invalid_image_prevents_takeoff(self):
        self.m.image_stamp = rospy.Time(0)
        self.assertFalse(self.m.start(None).success)
        self.m.takeoff_pub.publish.assert_not_called()

    def test_excessive_crossing_duration_rejects_takeoff(self):
        self.m.crossing['duration_s'] = self.m.crossing['max_duration_s'] + 1
        self.assertFalse(self.m.start(None).success)
        self.m.takeoff_pub.publish.assert_not_called()

    def test_takeoff_wait_does_not_publish_velocity(self):
        self.airborne('takeoff_wait')
        self.m.tick(None)
        self.m.velocity_pub.publish.assert_not_called()

    def test_ring_search_without_pose(self):
        self.airborne()
        result = self.m.ring_step(self.now)
        self.assertGreater(result.angular.z, 0)
        self.assertEqual(result.linear.x, 0)

    def test_fixed_yaw_search_holds_initial_heading_instead_of_spinning(self):
        self.airborne()
        self.m.servo = VisualServo(self.m.visual, True, 0.0)
        result = self.m.ring_step(self.now)
        self.assertEqual(result.angular.z, 0)
        self.assertEqual((result.linear.x, result.linear.y), (0, 0))

    def test_search_direction_changes_rotation_without_translation(self):
        for direction, sign in (('cw', -1), ('ccw', 1)):
            with self.subTest(direction=direction):
                self.airborne()
                self.m.visual['search_yaw_direction'] = direction
                result = self.m.ring_step(self.now)
                self.assertAlmostEqual(result.angular.z, sign * self.m.visual['search_yaw_command'])
                self.assertEqual((result.linear.x, result.linear.y), (0, 0))

    def test_search_direction_does_not_change_fixed_yaw_or_visual_correction(self):
        self.airborne()
        self.m.visual['search_yaw_direction'] = 'cw'
        self.m.servo = VisualServo(self.m.visual, True, 0.2)
        self.assertGreater(self.m.search_yaw_command(0), 0)
        self.m.servo = VisualServo(self.m.visual, False, 0)
        observation = dict(stamp=100, bearing=.1, roundness=.99, diameter_px=300)
        self.assertGreater(self.m.servo.step(100, observation, 0)[2], 0)

    def test_invalid_search_direction_is_rejected(self):
        cfg = load('rmtt_mission/config/mission.yaml')
        cfg['visual_servo']['search_yaw_direction'] = 'left'
        with self.assertRaisesRegex(ValueError, 'search_yaw_direction'):
            validate_competition_settings(cfg)

    def test_fixed_yaw_search_corrects_heading_drift(self):
        self.airborne()
        self.m.servo = VisualServo(self.m.visual, True, 0.0)
        self.m.initial_yaw = 0.2
        result = self.m.ring_step(self.now)
        self.assertGreater(result.angular.z, 0)
        self.assertLessEqual(result.angular.z, self.m.visual['max_yaw_command'])

    def test_transient_candidate_does_not_lock_or_trigger_loss_landing(self):
        self.airborne()
        self.m.observation = dict(stamp=self.now.to_sec(), bearing=0, elevation=0, roundness=0.99, diameter_px=300)
        self.m.ring_step(self.now)
        self.assertFalse(self.m.seen_ring)
        self.assertEqual(self.m.phase, 'confirm_ring')
        self.m.observation = None
        self.now = rospy.Time(104)
        self.m.imu.header.stamp = self.m.range.header.stamp = self.m.image_stamp = self.now
        self.m.tick(None)
        self.assertEqual(self.m.state, 'RING')
        self.m.land_pub.publish.assert_not_called()

    def test_only_distinct_consecutive_frames_lock_target(self):
        self.airborne()
        self.m.servo.step = Mock(return_value=(0, 0, 0, False))
        self.m.observation = dict(stamp=self.now.to_sec(), bearing=0, elevation=0, roundness=0.99, diameter_px=300)
        for _ in range(10):
            self.m.ring_step(self.now)
        self.assertEqual(self.m.target_lock_count, 1)
        self.assertFalse(self.m.seen_ring)
        for i in range(1, self.m.visual['target_lock_frames']):
            self.now = rospy.Time.from_sec(100 + 0.1 * i)
            self.m.observation = dict(stamp=self.now.to_sec(), bearing=0, elevation=0, roundness=0.99, diameter_px=300)
            self.m.ring_step(self.now)
        self.assertTrue(self.m.seen_ring)
        self.m.servo.step.assert_called_once()

    def test_intermittent_detections_preserve_votes_and_commit_on_fresh_alignment(self):
        self.airborne()
        self.m.servo = VisualServo(self.m.visual, True, 0.0)
        total = self.m.visual['target_lock_frames'] + self.m.visual['aligned_frames'] - 1
        for i in range(total):
            self.now = rospy.Time.from_sec(100 + i * 0.4)
            self.m.imu.header.stamp = self.m.range.header.stamp = self.now
            self.m.observation = dict(stamp=self.now.to_sec(), bearing=0, elevation=0,
                                      roundness=0.90, diameter_px=200)
            result = self.m.ring_step(self.now)
            if i < total - 1:
                self.now = rospy.Time.from_sec(100.1 + i * 0.4)
                self.m.imu.header.stamp = self.m.range.header.stamp = self.now
                self.m.observation = None
                hold = self.m.ring_step(self.now)
                self.assertEqual((hold.linear.x, hold.linear.y), (0, 0))
                self.assertNotEqual(self.m.phase, 'traverse')
        self.assertNotEqual(self.m.phase, 'traverse')
        for i in range(3):
            self.now = rospy.Time.from_sec(102 + i * 0.2)
            self.m.imu.header.stamp = self.m.range.header.stamp = self.now
            self.m.observation = dict(stamp=self.now.to_sec(), bearing=0, elevation=0,
                                      roundness=0.9, diameter_px=200)
            result = self.m.ring_step(self.now)
        self.assertEqual(self.m.phase, 'traverse')
        self.assertEqual(result.linear.x, self.m.crossing['forward_command'])

    def test_long_detection_gap_resets_votes_without_committing(self):
        self.airborne()
        self.m.target_lock_count = 2
        self.m.target_lock_stamp = 98.5
        self.m.seen_ring, self.m.last_seen = True, rospy.Time.from_sec(98.5)
        self.m.servo.aligned = 2
        self.m.observation = None
        command = self.m.ring_step(self.now)
        self.assertEqual(self.m.target_lock_count, 0)
        self.assertEqual(self.m.servo.aligned, 0)
        self.assertEqual((command.linear.x, command.linear.y), (0, 0))
        self.assertNotEqual(self.m.phase, 'traverse')

    def test_committed_crossing_keeps_forward_command_when_ring_disappears(self):
        self.airborne('traverse')
        self.m.observation = None
        command = self.m.ring_step(self.now)
        self.assertEqual(command.linear.x, self.m.crossing['forward_command'])
        self.assertEqual(self.m.phase, 'traverse')

    def test_loss_message_reports_the_actual_detector_rejection(self):
        self.airborne()
        self.m.seen_ring, self.m.last_seen = True, rospy.Time(95)
        self.m.image_reason = 'Multiple distinct grayscale rings detected: 2'
        self.m.tick(None)
        self.assertEqual(self.m.state, 'LAND')
        self.assertIn('Multiple distinct grayscale rings', self.m.reason)

    def test_stale_imu_requests_landing(self):
        self.airborne()
        self.m.imu.header.stamp = rospy.Time(90)
        self.m.tick(None)
        self.assertEqual(self.m.state, 'LAND')
        self.m.land_pub.publish.assert_called_once()

    def test_lost_target_requests_landing(self):
        self.airborne()
        self.m.seen_ring, self.m.last_seen = True, rospy.Time(95)
        self.m.tick(None)
        self.assertEqual(self.m.state, 'LAND')
        self.m.land_pub.publish.assert_called_once()

    def test_early_pose_does_not_end_committed_crossing(self):
        self.airborne('traverse')
        self.m.pose = PoseStamped()
        self.m.pose.header.stamp = self.now
        result = self.m.ring_step(self.now)
        self.assertEqual(self.m.state, 'RING')
        self.assertEqual(result.linear.x, self.m.crossing['forward_command'])

    def test_finished_crossing_stops_forward_before_pose_acquisition(self):
        self.airborne('traverse')
        self.m.forward_time = self.m.crossing['duration_s']
        result = self.m.ring_step(self.now)
        self.assertEqual((self.m.state, self.m.phase), ('CARPET', 'acquire_pose'))
        self.assertEqual(result.linear.x, 0)
        self.m.path_pub.publish.assert_not_called()

    def test_handoff_requires_unique_post_crossing_pose_samples(self):
        self.airborne('traverse')
        self.m.forward_time = self.m.crossing['duration_s']
        self.m.pose_acquire_since = self.now
        self.m.ring_step(self.now)
        self.m.send_route = Mock()
        p = PoseStamped()
        p.pose.orientation.w = 1
        p.header.frame_id = self.m.cfg['frames']['map_frame']
        p.header.stamp = rospy.Time(99.9)
        self.m.pose = p
        self.m.carpet_step(self.now)
        self.assertEqual(self.m.stable_poses, 0)
        p.header.stamp = rospy.Time(100)
        for _ in range(20):
            self.m.carpet_step(self.now)
        self.assertEqual(self.m.stable_poses, 1)
        self.m.send_route.assert_not_called()
        for i in range(1, self.m.carpet['localization_frames']):
            self.now = rospy.Time.from_sec(100 + i * 0.05)
            p.header.stamp = self.now
            self.m.carpet_step(self.now)
        self.assertEqual(self.m.phase, 'to_start')
        self.m.send_route.assert_called_once_with(self.m.carpet['start_xy_m'], self.now)

    def test_navigation_visits_start_then_goal_and_stops(self):
        m = self.m
        self.airborne()
        m.state, m.phase = 'CARPET', 'to_start'
        m.planner = Mock()
        m.planner.clear.return_value = True
        m.pose = PoseStamped()
        m.pose.header.stamp = self.now
        m.pose.pose.orientation.w = 1
        m.route, m.nav.route_id = 5, 5
        m.nav.status = 'reached'
        m.command = NavigationCommand()
        m.command.header.stamp = self.now
        m.command.route_id = 5
        m.route_sent = rospy.Time(98)
        m.send_route = Mock()
        m.carpet_step(self.now)
        m.send_route.assert_called_once_with(m.carpet['goal_xy_m'], self.now)
        self.assertEqual(m.phase, 'to_goal')
        result = m.carpet_step(self.now)
        self.assertEqual(m.state, 'COMPLETE')
        self.assertEqual(result, type(result)())
        self.assertFalse(m.nav_active)

    def test_carpet_pose_loss_never_forwards_navigation(self):
        self.airborne()
        self.m.state, self.m.phase = 'CARPET', 'to_start'
        self.m.tick(None)
        self.assertEqual(self.m.state, 'ABORTED')
        command = self.m.velocity_pub.publish.call_args[0][0]
        self.assertEqual(command, type(command)())



class StartupTest(unittest.TestCase):
    def test_node_constructs_and_registers_services_without_pose(self):
        cfg = load('rmtt_mission/config/mission.yaml')
        cfg.update(enable_flight=False)
        # Default startup must use only the embedded real calibration.
        with patch('competition_node.rospy.get_param', return_value=cfg), \
                patch('competition_node.rospy.Publisher'), patch('competition_node.rospy.Subscriber') as subscriber, \
                patch('competition_node.rospy.Service') as service, patch('competition_node.rospy.on_shutdown'), \
                patch('competition_node.rospy.Timer'), patch('builtins.open', side_effect=AssertionError('External configuration read')):
            node = CompetitionMission()
        self.assertIsNone(node.pose)
        self.assertIsNone(node.velocity_pub)
        self.assertEqual({call.args[0] for call in service.call_args_list}, {'~start', '~abort', '~land_now'})
        self.assertTrue({'pose', 'imu', 'image', 'range'}.issubset({call.args[0] for call in subscriber.call_args_list}))

    def test_height_and_frame_have_one_source(self):
        raw = yaml.safe_load((ROOT / 'rmtt_mission/config/mission.yaml').read_text())
        raw['flight']['fixed_height_m'] = 1.73
        raw['frames']['map_frame'] = 'test_carpet'
        resolved = resolve_settings(raw)
        self.assertEqual(perception_settings(resolved)['target']['gate']['center_height_m'], 1.73)
        self.assertEqual(resolved['navigation']['frames']['map_frame'], 'test_carpet')
        self.assertNotIn('perception_stage', raw)
        self.assertNotIn('task_points', raw)
        self.assertNotIn('target', raw)

    def test_navigation_reads_the_same_single_yaml(self):
        raw = yaml.safe_load((ROOT / 'rmtt_mission/config/mission.yaml').read_text())
        raw['frames']['map_frame'] = 'single_file_frame'
        raw['navigation']['controller']['proportional_gain']['horizontal'] = 0.83
        with patch('navigation_node.rospy.get_param', return_value=raw), \
                patch('navigation_node.rospy.Publisher'), patch('navigation_node.rospy.Subscriber'), \
                patch('navigation_node.rospy.Timer'):
            node = Navigation()
        self.assertEqual(node.cfg['map_frame'], 'single_file_frame')
        self.assertEqual(node.cfg['kp_xy'], 0.83)

    def test_legacy_sim_navigation_is_unchanged(self):
        legacy = yaml.safe_load((ROOT / 'rmtt_navigation/config/controller_sim.yaml').read_text())
        with patch('navigation_node.rospy.get_param', return_value=legacy), \
                patch('navigation_node.rospy.Publisher'), patch('navigation_node.rospy.Subscriber'), \
                patch('navigation_node.rospy.Timer'):
            node = Navigation()
        self.assertEqual(node.cfg['map_frame'], legacy['frames']['map_frame'])
        self.assertEqual(node.cfg['max_xy_speed'], legacy['controller']['command_limit']['linear_xy'])

    def test_search_yaw_can_exceed_alignment_limit_within_driver_limit(self):
        cfg = load('rmtt_mission/config/mission.yaml')
        cfg['visual_servo']['search_yaw_command'] = 0.30
        cfg['visual_servo']['max_yaw_command'] = 0.25
        cfg['navigation']['controller']['command_limit']['angular_z'] = 0.35
        validate_competition_settings(cfg)

    def test_search_yaw_above_driver_limit_reports_both_values(self):
        cfg = load('rmtt_mission/config/mission.yaml')
        cfg['visual_servo']['search_yaw_command'] = 0.40
        cfg['navigation']['controller']['command_limit']['angular_z'] = 0.35
        with self.assertRaisesRegex(ValueError, 'search_yaw_command=0.400.*angular_z=0.350'):
            validate_competition_settings(cfg)

    def test_invalid_parameters_are_rejected(self):
        cfg = load('rmtt_mission/config/mission.yaml')
        validate_competition_settings(cfg)
        cases = [('carpet_navigation', 'localization_frames', 0),
                 ('visual_servo', 'control_rate_hz', 0),
                 ('visual_servo', 'search_yaw_command', 100),
                 ('crossing', 'duration_s', float('nan')),
                 ('crossing', 'forward_command', -1)]
        for section, key, value in cases:
            with self.subTest(key=key):
                invalid = copy.deepcopy(cfg)
                invalid[section][key] = value
                with self.assertRaises(ValueError):
                    validate_competition_settings(invalid)

class CompetitionRouteTest(unittest.TestCase):
    def test_rule_radar_zones_have_continuously_safe_route(self):
        c = load('rmtt_mission/config/mission.yaml')
        m, f = c['map'], c['flight']
        planner = Planner([m['bounds'][k] for k in ('x_min_m', 'x_max_m', 'y_min_m', 'y_max_m')],
                          m['grid_resolution_m'],
                          [{'x': o['x_m'], 'y': o['y_m'], 'radius': o['radius_m']} for o in m['obstacles']],
                          f['vehicle_radius_m'] + f['safety_clearance_m'])
        route = planner.plan(c['carpet_navigation']['start_xy_m'], c['carpet_navigation']['goal_xy_m'])
        self.assertEqual(tuple(route[0]), tuple(c['carpet_navigation']['start_xy_m']))
        self.assertEqual(tuple(route[-1]), tuple(c['carpet_navigation']['goal_xy_m']))
        self.assertTrue(all(planner.clear(a, b) for a, b in zip(route, route[1:])))


if __name__ == '__main__':
    unittest.main()
