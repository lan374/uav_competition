#!/usr/bin/env python3
"""Simulation-only ideal ToF/IMU and carpet visibility; never connect a driver."""
import copy
import math
import cv2
import numpy as np
import rospy
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image, Imu, Range


class FlowSensors:
    def __init__(self):
        self.carpet_x = float(rospy.get_param('~carpet_x'))
        self.last_stamp = rospy.Time(0)
        self.fixture = rospy.get_param('~vision_fixture', False)
        self.image = rospy.Publisher('/flow/image_fixture', Image, queue_size=1) if self.fixture else None
        self.bridge = CvBridge()
        self.image_stamp = rospy.Time(0)
        self.pose = rospy.Publisher('/flow/pose', PoseStamped, queue_size=1)
        self.imu = rospy.Publisher('/flow/imu', Imu, queue_size=1)
        self.range = rospy.Publisher('/flow/range', Range, queue_size=1)
        rospy.Subscriber('/ground_truth/state', Odometry, self.update, queue_size=1)

    def update(self, msg):
        if (msg.header.stamp - self.last_stamp).to_sec() < 0.02:
            return
        self.last_stamp = msg.header.stamp
        imu = Imu()
        imu.header.stamp, imu.header.frame_id = msg.header.stamp, 'base_link'
        imu.orientation = copy.deepcopy(msg.pose.pose.orientation)
        imu.angular_velocity = copy.deepcopy(msg.twist.twist.angular)
        self.imu.publish(imu)
        tof = Range()
        tof.header = copy.deepcopy(imu.header)
        tof.radiation_type, tof.field_of_view = Range.INFRARED, 0.1
        tof.min_range, tof.max_range = 0.0, 10.0
        tof.range = max(0.0, min(10.0, msg.pose.pose.position.z))
        self.range.publish(tof)
        if self.fixture and (msg.header.stamp - self.image_stamp).to_sec() >= .05:
            self.image_stamp = msg.header.stamp
            q = imu.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            frame = np.full((480, 640, 3), 210, np.uint8)
            # Controlled raw-image fixture: yaw affects centre/ellipticity;
            # apparent size stays fixed. It deliberately does not model depth,
            # perspective during approach, textures, occlusion or camera pitch.
            bearing = math.atan2(-msg.pose.pose.position.y, 2.0) - yaw
            if abs(bearing) < 1.2 and msg.pose.pose.position.x < self.carpet_x:
                center = (int(round(320 - 320 * math.tan(bearing))), 240)
                cv2.ellipse(frame, center, (max(1, int(85 * abs(math.cos(yaw)))), 85),
                            0, 0, 360, (20, 20, 20), 5)
            image = self.bridge.cv2_to_imgmsg(frame, 'bgr8')
            image.header.stamp, image.header.frame_id = msg.header.stamp, 'front_cam_optical_frame'
            self.image.publish(image)
        # Ground truth is withheld until the body passes the fixture plane.
        # Only this test adapter knows the plane; the mission does not.
        if msg.pose.pose.position.x >= self.carpet_x:
            pose = PoseStamped()
            pose.header.stamp, pose.header.frame_id = msg.header.stamp, 'world'
            pose.pose = copy.deepcopy(msg.pose.pose)
            self.pose.publish(pose)


if __name__ == '__main__':
    rospy.init_node('competition_flow_sensors')
    FlowSensors()
    rospy.spin()
