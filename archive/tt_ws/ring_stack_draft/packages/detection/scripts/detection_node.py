#!/usr/bin/env python3
"""Publish observations only. Never publish flight commands."""
import copy
import math
import threading
import time
import cv2
import numpy as np
import rospy
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PoseStamped, QuaternionStamped
from sensor_msgs.msg import Image, CameraInfo
from ring_detection.vision import detect_qr_pose, find_circle


def normal_quaternion(normal):
    normal = np.asarray(normal, float)
    normal /= np.linalg.norm(normal)
    q = np.array([-normal[1], normal[0], 0., 1. + normal[2]])
    return q / np.linalg.norm(q)


class Detection:
    def __init__(self):
        self.cfg = rospy.get_param('/ring_mission')
        self.options = self.cfg['detection']
        self.bridge = CvBridge()
        self.detector = cv2.QRCodeDetector()
        self.lock = threading.Lock()
        self.image = self.info = None
        self.last = None
        topics = self.cfg['topics']
        self.pose_pub = rospy.Publisher(topics['ring_camera'], PoseStamped, queue_size=1)
        self.normal_pub = rospy.Publisher(topics['plane_camera'], QuaternionStamped, queue_size=1)
        rospy.Subscriber(topics['image'], Image, self.image_cb, queue_size=1, buff_size=2**24)
        rospy.Subscriber(topics['camera_info'], CameraInfo, self.info_cb, queue_size=1)

    def image_cb(self, msg):
        with self.lock:
            self.image = msg

    def info_cb(self, msg):
        if (msg.width <= 0 or msg.height <= 0 or msg.K[0] <= 0 or msg.K[4] <= 0
                or not np.isfinite(list(msg.K) + list(msg.D)).all()
                or msg.distortion_model not in ('', 'plumb_bob', 'rational_polynomial')
                or len(msg.D) not in (0, 4, 5, 8, 12, 14)):
            rospy.logwarn_throttle(5, 'Invalid camera calibration')
            with self.lock:
                self.info = None
            return
        with self.lock:
            self.info = msg

    def process(self):
        with self.lock:
            msg, info = self.image, self.info
        if msg is None or info is None or msg is self.last:
            return
        self.last = msg
        age = (rospy.Time.now() - msg.header.stamp).to_sec()
        expected = self.cfg['camera']['frame_id'].strip('/')
        if (msg.header.stamp.is_zero() or not -0.05 <= age <= self.options['max_age_s']
                or msg.header.frame_id.strip('/') != expected):
            rospy.logwarn_throttle(5, 'Reject image: stale timestamp or unexpected optical frame')
            return
        try:
            image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            qr = detect_qr_pose(self.detector, image, info, self.options['qr_content'],
                                0., 0., self.options['qr_min_side_px'],
                                self.options['qr_max_reprojection_error_px'])
            if qr is None:
                return
            q = normal_quaternion(qr['normal'])
            normal_msg = QuaternionStamped(header=copy.deepcopy(msg.header))
            (normal_msg.quaternion.x, normal_msg.quaternion.y,
             normal_msg.quaternion.z, normal_msg.quaternion.w) = q
            # Publish a bearing-independent plane orientation even if no circle exists.
            if (rospy.Time.now() - msg.header.stamp).to_sec() > self.options['max_age_s']:
                return
            self.normal_pub.publish(normal_msg)
            obliquity = math.degrees(math.acos(float(np.clip(qr['normal'][2], -1, 1))))
            if obliquity > self.options['max_range_obliquity_deg']:
                return  # Apparent-circle size is only used approximately head-on.
            width, height = self.options['width'], self.options['height']
            small = cv2.resize(image, (width, height))
            center = np.mean(qr['corners'], axis=0)
            center = (center[0] * width / image.shape[1], center[1] * height / image.shape[0])
            circle = find_circle(small, self.options['min_radius_px'],
                                 self.options['max_radius_px'], self.options['hough_threshold'], center)
            if circle is None:
                return
            matrix = np.array(info.K, float).reshape(3, 3)
            matrix[0, :] *= width / info.width
            matrix[1, :] *= height / info.height
            distortion = np.array(info.D, float)
            distortion = distortion if distortion.size else None
            x, y, radius = circle
            # Undistort the center and opposite rim samples before using diameter.
            points = np.array([[[x,y]], [[x-radius,y]], [[x+radius,y]],
                               [[x,y-radius]], [[x,y+radius]]], np.float64)
            points = cv2.undistortPoints(points, matrix, distortion).reshape(-1, 2)
            diameter = (np.linalg.norm(points[2]-points[1]) +
                        np.linalg.norm(points[4]-points[3])) / 2
            if diameter <= 0:
                return
            depth = self.cfg['ring']['inner_diameter_m'] / diameter
            if not self.options['min_range_m'] <= depth <= self.options['max_range_m']:
                return
            if (rospy.Time.now() - msg.header.stamp).to_sec() > self.options['max_age_s']:
                return
            pose = PoseStamped(header=copy.deepcopy(msg.header))
            pose.pose.position.x = float(points[0, 0] * depth)
            pose.pose.position.y = float(points[0, 1] * depth)
            pose.pose.position.z = float(depth)
            pose.pose.orientation = normal_msg.quaternion
            self.pose_pub.publish(pose)
        except (CvBridgeError, cv2.error, ValueError) as error:
            rospy.logwarn_throttle(5, 'Detection rejected: %s', error)

    def run(self):
        while not rospy.is_shutdown():
            self.process()
            time.sleep(0.03)


if __name__ == '__main__':
    rospy.init_node('ring_detection')
    Detection().run()
