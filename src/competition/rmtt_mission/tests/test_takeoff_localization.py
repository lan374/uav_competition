"""Run under the sourced ROS workspace; no ROS master or driver required."""
import sys
import threading
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import rospy
import yaml
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Range

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from mission_node import Mission


class TakeoffLocalizationTest(unittest.TestCase):
    def setUp(self):
        self.now = rospy.Time(100)
        self.time_patch = patch('mission_node.rospy.Time.now', return_value=self.now)
        self.time_patch.start()
        self.addCleanup(self.time_patch.stop)
        self.log_patch = patch('mission_node.rospy.logerr')
        self.log_patch.start()
        self.addCleanup(self.log_patch.stop)
        settings = yaml.safe_load((Path(__file__).resolve().parents[1] / 'config/mission_sim.yaml').read_text())
        settings['enable_flight'] = True
        settings['system']['site_configured'] = True
        self.m = Mission.__new__(Mission)
        m = self.m
        m.cfg = Mission._normalize_settings(settings)
        m.cfg['require_pose_before_takeoff'] = False
        m.cfg['state_timeouts']['TAKEOFF'] = 20.0
        m.state, m.phase, m.reason = 'IDLE', '', ''
        m.shared_namespace = '/gate_mission'
        m.pose = None
        m.range = Range()
        m.range.header.stamp = self.now
        m.range.range = 0.1
        m.nav_received = self.now
        m.takeoff_pub = Mock()
        m.land_pub = Mock()
        m.velocity_pub = Mock()
        for pub in (m.takeoff_pub, m.land_pub, m.velocity_pub):
            pub.get_num_connections.return_value = 1
        m.planner = Mock()
        m.planner.return_value.clear.return_value = True
        m.observations = Mock()
        m.stop_navigation = Mock()
        m.send_route = Mock()
        m.forward_command = Mock()
        m.status_pub = Mock()
        m.lock = threading.RLock()
        m.nav_active = False
        m.route = 0
        m.flight_owned = False
        navigation = {'frames': {'map_frame': m.cfg['map_frame']},
                      'safety': {'max_path_deviation_m': 0.01}}
        perception = {'frames': {'map_frame': m.cfg['map_frame']}, 'target': {'gate': {
            'center_height_m': m.cfg['flight_height'],
            'inner_radius_m': m.cfg['gate_inner_radius'],
            'outer_radius_m': m.cfg['gate_outer_radius']}}}
        self.params_patch = patch('mission_node.rospy.get_param', side_effect=lambda key, default: (
            navigation if key.endswith('/navigation') else perception))
        self.params_patch.start()
        self.addCleanup(self.params_patch.stop)

    def waiting(self):
        self.m.state, self.m.phase = 'TAKEOFF', 'wait'
        self.m.state_since = rospy.Time(95)
        self.m.flight_owned = True

    def pose(self, stamp=100, offset=0.0):
        pose = PoseStamped()
        pose.header.stamp = rospy.Time(stamp)
        pose.header.frame_id = self.m.cfg['map_frame']
        pose.pose.orientation.w = 1.0
        pose.pose.position.x = self.m.cfg['takeoff'][0] + offset
        pose.pose.position.y = self.m.cfg['takeoff'][1]
        self.m.pose = pose

    def test_start_without_ground_pose(self):
        result = self.m.start(None)
        self.assertTrue(result.success, result.message)
        self.m.takeoff_pub.publish.assert_called_once()
        self.assertEqual((self.m.state, self.m.phase), ('TAKEOFF', 'wait'))
        self.m.send_route.assert_not_called()

    def test_strict_mode_still_requires_ground_pose(self):
        self.m.cfg['require_pose_before_takeoff'] = True
        result = self.m.start(None)
        self.assertFalse(result.success)
        self.m.takeoff_pub.publish.assert_not_called()

    def test_ground_tof_still_required(self):
        self.m.range.header.stamp = rospy.Time(1)
        result = self.m.start(None)
        self.assertFalse(result.success)
        self.assertIn('ToF', result.message)
        self.m.takeoff_pub.publish.assert_not_called()

    def test_missing_stale_and_future_pose_do_not_start_navigation(self):
        for stamp in (None, 90, 101):
            with self.subTest(stamp=stamp):
                self.waiting()
                self.m.pose = None
                if stamp is not None:
                    self.pose(stamp)
                self.m.tick(None)
                self.assertEqual(self.m.phase, 'wait')
                self.m.send_route.assert_not_called()
                self.m.land_pub.publish.assert_not_called()

    def test_fresh_pose_allows_height_route(self):
        self.waiting()
        self.pose()
        self.m.tick(None)
        self.assertEqual(self.m.phase, 'height')
        self.m.send_route.assert_called_once()

    def test_localization_timeout_requests_landing(self):
        self.waiting()
        self.m.state_since = rospy.Time(79)
        self.m.tick(None)
        self.assertEqual((self.m.state, self.m.phase), ('LAND', 'descend'))
        self.m.land_pub.publish.assert_called_once()
        self.m.send_route.assert_not_called()

    def test_wrong_takeoff_position_requests_landing(self):
        self.waiting()
        self.pose(offset=5.0)
        self.m.tick(None)
        self.assertEqual((self.m.state, self.m.phase), ('LAND', 'descend'))
        self.m.land_pub.publish.assert_called_once()
        self.m.send_route.assert_not_called()

    def test_pose_loss_after_wait_still_aborts(self):
        self.waiting()
        self.m.phase = 'height'
        self.m.tick(None)
        self.assertEqual(self.m.state, 'ABORTED')


if __name__ == '__main__':
    unittest.main()
