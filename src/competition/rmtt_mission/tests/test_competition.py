"""Current two-stage mission regression tests; no aircraft/ROS master."""
import copy
import sys
import threading
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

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
    if relative == 'rmtt_navigation/config/controller.yaml':
        return load('rmtt_mission/config/mission.yaml')['navigation']
    return yaml.safe_load((ROOT / relative).read_text())


def camera():
    return dict(image_width=960, image_height=720, distortion_model='plumb_bob',
                camera_matrix={'data': [929.562627, 0, 487.474037, 0, 928.604856, 363.165223, 0, 0, 1]},
                distortion_coefficients={'data': [-0.016272, 0.093492, 0.000093, 0.002999, 0]})


class MissionTest(unittest.TestCase):
    def test_driver_direction_conversion_preserves_internal_command(self):
        from geometry_msgs.msg import Twist
        self.m.flight_owned = True
        for sign in (-1, 1):
            with self.subTest(sign=sign):
                self.m.flight['driver_forward_sign'] = sign
                command = Twist()
                command.linear.x, command.linear.y, command.linear.z = 0.14, 0.03, -0.05
                command.angular.z = 0.1
                self.m.publish_command(self.now, command)
                actual = self.m.velocity_pub.publish.call_args[0][0]
                self.assertAlmostEqual(actual.linear.x, sign * 0.14)
                self.assertEqual(command.linear.x, 0.14)
                self.assertEqual(actual.linear.y, command.linear.y)
                self.assertEqual(actual.linear.z, command.linear.z)
                self.assertEqual(actual.angular.z, command.angular.z)
                self.assertEqual(self.m.preview_pub.publish.call_args[0][0].twist.linear.x, 0.14)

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
        m.takeoff = m.cfg['takeoff']
        m.height_samples = __import__('collections').deque()
        m.last_height_stamp = None
        m.target_lock_count, m.target_lock_stamp = 0, None
        m.visual, m.flight, m.validation = m.cfg['visual_servo'], m.cfg['flight'], m.cfg['validation']
        m.crossing, m.carpet = m.cfg['crossing'], m.cfg['carpet_navigation']
        m.servo = VisualServo(m.visual)
        m.state, m.phase, m.reason = 'IDLE', '', ''
        m.lock, m.sensor_lock = threading.RLock(), threading.RLock()
        m.image_lock = threading.Lock()
        m.detector = Mock()
        m.pending_image = None
        m.ring_detection_after = None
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
        m.range.range = (m.flight.get('search_height_m', m.flight['fixed_height_m'])
                         if phase not in ('descend', 'traverse') else m.flight['fixed_height_m'])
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


    def test_takeoff_wait_does_not_publish_velocity(self):
        self.airborne('takeoff_wait')
        self.m.tick(None)
        self.m.velocity_pub.publish.assert_not_called()

    def test_ring_search_without_pose(self):
        self.airborne()
        result = self.m.ring_step(self.now)
        self.assertGreater(result.angular.z, 0)
        self.assertEqual(result.linear.x, 0)

    def test_reacquisition_holds_initial_heading_instead_of_spinning(self):
        self.airborne()
        self.m.servo = VisualServo(self.m.visual, True, 0.0)
        self.m.heading_search_state().observe(0, 0, 0)
        result = self.m.ring_step(self.now)
        self.assertEqual(result.angular.z, 0)
        self.assertEqual(result.linear.x, 0)
        self.assertGreater(result.linear.y, 0)

    def test_search_direction_changes_rotation_without_translation(self):
        for direction, sign in (('cw', -1), ('ccw', 1)):
            with self.subTest(direction=direction):
                self.airborne()
                self.m.visual['search_yaw_direction'] = direction
                result = self.m.ring_step(self.now)
                self.assertAlmostEqual(result.angular.z, sign * self.m.visual['search_yaw_command'])
                self.assertEqual((result.linear.x, result.linear.y), (0, 0))


    def test_invalid_search_direction_is_rejected(self):
        cfg = load('rmtt_mission/config/mission.yaml')
        cfg['visual_servo']['search_yaw_direction'] = 'left'
        with self.assertRaisesRegex(ValueError, 'search_yaw_direction'):
            validate_competition_settings(cfg)

    def test_fixed_yaw_search_corrects_heading_drift(self):
        self.airborne()
        self.m.servo = VisualServo(self.m.visual, True, 0.0)
        self.m.initial_yaw = 0.2
        self.m.heading_search_state().observe(0, 0, .2)
        result = self.m.ring_step(self.now)
        self.assertGreater(result.angular.z, 0)
        self.assertLessEqual(result.angular.z, self.m.visual['max_yaw_command'])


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
        self.assertEqual(self.m.state, 'RING')
        self.assertIn('Multiple distinct grayscale rings', self.m.reason)


    def test_invalid_pose_does_not_end_committed_crossing(self):
        self.airborne('traverse')
        self.m.pose = PoseStamped()
        self.m.pose.header.stamp = self.now
        result = self.m.ring_step(self.now)
        self.assertEqual(self.m.state, 'RING')
        self.assertEqual(result.linear.x, self.m.crossing['forward_command'])


    def test_navigation_visits_start_via_then_goal_and_stops(self):
        m = self.m
        m.carpet['land_at_finish'] = False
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
        m.send_route.assert_called_once_with(m.carpet['via_points_xy_m'][0], self.now)
        self.assertEqual(m.phase, 'to_via')
        m.carpet_step(self.now)
        m.send_route.assert_called_with(m.carpet['via_points_xy_m'][1], self.now)
        self.assertEqual(m.phase, 'to_via')
        self.assertEqual(m.via_index, 1)
        m.carpet_step(self.now)
        m.send_route.assert_called_with(m.carpet['goal_xy_m'], self.now)
        self.assertEqual(m.phase, 'to_goal')
        result = m.carpet_step(self.now)
        self.assertEqual(m.state, 'COMPLETE')
        self.assertEqual(result, type(result)())
        self.assertFalse(m.nav_active)

    def test_carpet_pose_loss_never_forwards_navigation(self):
        self.airborne()
        self.m.state, self.m.phase = 'CARPET', 'to_start'
        self.m.tick(None)
        self.assertEqual((self.m.state, self.m.phase), ('CARPET', 'to_start'))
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
        raw.setdefault('frames', {})['map_frame'] = 'test_carpet'
        resolved = resolve_settings(raw)
        self.assertEqual(perception_settings(resolved)['target']['gate']['center_height_m'], 1.73)
        self.assertEqual(resolved['navigation']['frames']['map_frame'], 'test_carpet')
        self.assertNotIn('perception_stage', raw)
        self.assertNotIn('task_points', raw)
        self.assertNotIn('target', raw)

    def test_navigation_reads_the_same_single_yaml(self):
        raw = yaml.safe_load((ROOT / 'rmtt_mission/config/mission.yaml').read_text())
        raw.setdefault('frames', {})['map_frame'] = 'single_file_frame'
        raw['navigation']['controller'].setdefault('proportional_gain', {})['horizontal'] = 0.83
        with patch('navigation_node.rospy.get_param', return_value=raw), \
                patch('navigation_node.rospy.Publisher'), patch('navigation_node.rospy.Subscriber'), \
                patch('navigation_node.rospy.Timer'):
            node = Navigation()
        self.assertEqual(node.cfg['map_frame'], 'single_file_frame')
        self.assertEqual(node.cfg['kp_xy'], 0.83)
        mission = resolve_settings(raw)
        self.assertEqual(node.map, mission['map'])
        self.assertEqual(node.cfg['pose_timeout'], mission['validation']['pose_timeout_s'])
        self.assertEqual(mission['navigation']['safety']['command_timeout_s'],
                         mission['validation']['navigation_timeout_s'])
        self.assertTrue(node.cfg['planar'])
        self.assertAlmostEqual(node.margin, 0.10)
        self.assertEqual(node.cfg['lookahead'], 0.15)
        self.assertEqual(node.cfg['position_tolerance'], mission['navigation']['controller']['arrival_tolerance']['horizontal_position_m'])
        self.assertEqual(node.radar_clearance, mission['navigation']['planner']['radar_clearance_m'])
        self.assertEqual(node.cfg['max_xy_speed'], mission['navigation']['controller']['command_limit']['navigation_linear_xy'])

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

    def test_search_yaw_above_driver_limit_is_clamped_at_output(self):
        cfg = load('rmtt_mission/config/mission.yaml')
        cfg['visual_servo']['search_yaw_command'] = 0.40
        validate_competition_settings(cfg)

    def test_invalid_parameters_are_rejected(self):
        cfg = load('rmtt_mission/config/mission.yaml')
        validate_competition_settings(cfg)
        cases = [('flight', 'driver_forward_sign', 0),
                 ('visual_servo', 'control_rate_hz', 0),
                 ('crossing', 'descent_command', float('nan')),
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
