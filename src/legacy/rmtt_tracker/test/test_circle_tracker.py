#!/usr/bin/env python3
"""Offline geometry and stop-behavior regression tests; no ROS master needed."""
import importlib.util
import math
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np
from cv_bridge import CvBridge
from geometry_msgs.msg import Quaternion
from sensor_msgs.msg import CameraInfo

script = Path(__file__).resolve().parents[1] / 'scripts/rmtt_circle_tracker.py'
spec = importlib.util.spec_from_file_location('circle_tracker', script)
tracker = importlib.util.module_from_spec(spec)
spec.loader.exec_module(tracker)


def calibration():
    return CameraInfo(width=360, height=270, distortion_model='plumb_bob',
                      K=[300, 0, 180, 0, 300, 135, 0, 0, 1], D=[0.0] * 5)


class CircleTrackerTests(unittest.TestCase):
    def test_detection(self):
        image = np.zeros((270, 360, 3), np.uint8)
        self.assertIsNone(tracker.find_circle(image, 20, 120, 30))
        cv2.circle(image, (180, 135), 80, (255, 255, 255), 4)
        circle = tracker.find_circle(image, 20, 120, 30)
        self.assertIsNotNone(circle)
        self.assertAlmostEqual(circle[0], 180, delta=5)
        self.assertAlmostEqual(circle[2], 80, delta=6)

    def test_mount_pitch_compensation(self):
        pitch = math.radians(15)
        circle = (180, 135 - 300 * math.tan(pitch), 80)
        ray = tracker.circle_ray(circle, calibration(), 360, 270, 15, 0)
        self.assertAlmostEqual(ray[1], 0, places=6)
        self.assertAlmostEqual(ray[2], 0, places=6)
        normal = Quaternion(x=math.sin(pitch / 2), w=math.cos(pitch / 2))
        self.assertAlmostEqual(tracker.plane_yaw(normal, 15, 0), 0, places=6)

    def test_compensated_aim_round_trip(self):
        info = calibration()
        for pitch, yaw in ((0, 0), (10, 5), (-10, -5)):
            x, y = tracker.aim_pixel(info, 360, 270, pitch, yaw)
            ray = tracker.circle_ray((x, y, 80), info, 360, 270, pitch, yaw)
            self.assertGreater(ray[0], 0)
            self.assertAlmostEqual(ray[1], 0, places=6)
            self.assertAlmostEqual(ray[2], 0, places=6)

    def test_speed_limits(self):
        command = self.command((180, 135, 1), (1, 100, -100), 10)
        self.assertEqual(command.linear.x, 0)
        self.assertEqual(command.linear.y, 0.2)
        self.assertEqual(command.linear.z, -0.2)
        self.assertEqual(command.angular.z, 0.5)

    def test_plane_yaw_sign_and_normal_flip(self):
        angle = math.radians(20)
        q = Quaternion(y=math.sin(angle / 2), w=math.cos(angle / 2))
        self.assertAlmostEqual(tracker.plane_yaw(q, 0, 0), -angle)
        self.assertAlmostEqual(tracker.plane_yaw(q, 0, 20), 0, places=6)
        self.assertAlmostEqual(tracker.plane_yaw(Quaternion(x=1), 0, 0), 0)
        self.assertIsNone(tracker.plane_yaw(Quaternion(), 0, 0))

    def test_qr_decoding_and_content_filter(self):
        code = cv2.QRCodeEncoder_create().encode('nwpu')
        code = cv2.copyMakeBorder(code, 4, 4, 4, 4, cv2.BORDER_CONSTANT, value=255)
        code = cv2.resize(code, (330, 330), interpolation=cv2.INTER_NEAREST)
        image = np.full((720, 960, 3), 255, np.uint8)
        image[360:690, 300:630] = cv2.cvtColor(code, cv2.COLOR_GRAY2BGR)
        info = CameraInfo(width=960, height=720,
                          K=[900.,0,480,0,900,360,0,0,1], D=[0.0]*5)
        pose = tracker.detect_qr_pose(cv2.QRCodeDetector(), image, info,
                                     'nwpu', 0, 0, 40, 2.5)
        self.assertIsNotNone(pose)
        self.assertAlmostEqual(pose['yaw'], 0, places=4)
        self.assertIsNone(tracker.detect_qr_pose(cv2.QRCodeDetector(), image,
                          info, 'other', 0, 0, 40, 2.5))

    def test_qr_perspective_pose(self):
        square = np.array([[-.5,.5,0],[.5,.5,0],[.5,-.5,0],[-.5,-.5,0]], np.float64)
        matrix = np.array(calibration().K, np.float64).reshape(3, 3)
        rx, _ = cv2.Rodrigues(np.array([math.pi,0.,0.]))
        for angle in (-0.35, 0.35):
            ry, _ = cv2.Rodrigues(np.array([0.,angle,0.]))
            rvec, _ = cv2.Rodrigues(ry @ rx)
            points, _ = cv2.projectPoints(square, rvec, np.array([0.,.5,3.]), matrix, None)
            result = tracker.qr_yaw_from_corners(points, matrix, None, 0, 0, 24, 2.5)
            self.assertIsNotNone(result)
            self.assertAlmostEqual(result[0], -angle, places=4)
        self.assertIsNone(tracker.qr_yaw_from_corners(points * 0.01, matrix, None, 0, 0))

    def test_bottom_qr_selects_matching_ring(self):
        image = np.zeros((270,360,3), np.uint8)
        circles = np.array([[[180,100,60], [50,100,90]]], np.float32)
        with patch.object(tracker.cv2, 'HoughCircles', return_value=circles):
            self.assertEqual(tracker.find_circle(image,20,120,30,(180,170)), (180,100,60))
            self.assertIsNone(tracker.find_circle(image,20,120,30,(350,30)))

    def command(self, circle, ray, yaw):
        return tracker.tracking_velocity(
            circle, ray, yaw, 80, (0.3, 0.3, 0.3, 0.6),
            (0.2, 0.2, 0.2, 0.5), 0.05, math.radians(10))

    def test_centered_circle_still_corrects_yaw(self):
        command = self.command((180, 135, 40), (1, 0, 0), 0.3)
        self.assertGreater(command.angular.z, 0)
        self.assertEqual(command.linear.x, 0)
        self.assertEqual(command.linear.y, 0)
        command = self.command((180, 135, 40), (1, -0.5, 0.5), 0)
        self.assertGreater(command.linear.x, 0)
        self.assertLess(command.linear.y, 0)
        self.assertGreater(command.linear.z, 0)
        self.assertEqual(command.angular.z, 0)

    def test_no_qr_stops_and_qr_only_rotates(self):
        self.assert_zero(self.command((180, 135, 40), (1, 1, 1), None))
        command = self.command(None, None, -0.5)
        self.assertLess(command.angular.z, 0)
        self.assertEqual(command.linear.x, 0)
        self.assertEqual(command.linear.y, 0)
        self.assertEqual(command.linear.z, 0)

    def assert_zero(self, command):
        self.assertEqual((command.linear.x, command.linear.y, command.linear.z,
                          command.angular.z), (0, 0, 0, 0))

    def test_image_expiry_and_shutdown(self):
        clock = [10.0]
        image = np.zeros((270, 360, 3), np.uint8)
        cv2.circle(image, (180, 135), 80, (255, 255, 255), 4)
        def params(name, default):
            if name == '~show_image':
                return False
            return default
        def tick(_):
            clock[0] += 1.0
        with patch.object(tracker.rospy, 'get_param', side_effect=params), \
                patch.object(tracker.rospy, 'Publisher', side_effect=lambda *a, **k: Mock()), \
                patch.object(tracker.rospy, 'Subscriber', side_effect=lambda *a, **k: Mock()), \
                patch.object(tracker.rospy, 'loginfo'), \
                patch.object(tracker.rospy, 'logwarn_throttle'), \
                patch.object(tracker.rospy, 'is_shutdown', side_effect=[False, False, True]), \
                patch.object(tracker.time, 'monotonic', side_effect=lambda: clock[0]), \
                patch.object(tracker.time, 'sleep', side_effect=tick), \
                patch.object(tracker, 'detect_qr_pose', return_value={
                    'yaw': -0.3, 'error': 0.0,
                    'corners': np.array([[165,190],[195,190],[195,220],[165,220]])}):
            node = tracker.CircleTracker()
            node.info_callback(calibration())
            node.callback(CvBridge().cv2_to_imgmsg(image, encoding='bgr8'))
            node.run()
            messages = [call.args[0] for call in node.velocity_pub.publish.call_args_list]
            self.assertLess(messages[0].angular.z, 0)
            self.assert_zero(messages[1])
            self.assert_zero(messages[2])
            node.info_subscriber.unregister.assert_called_once()


if __name__ == '__main__':
    unittest.main()
