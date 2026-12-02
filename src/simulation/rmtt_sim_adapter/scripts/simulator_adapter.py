#!/usr/bin/env python3
"""统一 Gazebo 位姿坐标系，并用离地高度模拟底部 ToF。"""

import copy
import math

import rospy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Range


class SimulatorAdapter:
    """把仿真原始接口转换为任务主控要求的稳定接口。"""

    def __init__(self):
        self.output_frame = rospy.get_param('~output_frame_id', 'world')
        self.range_frame = rospy.get_param('~range_frame_id', 'base_link')
        self.ground_height = float(rospy.get_param('~ground_height_m', 0.0))
        self.minimum_range = float(rospy.get_param('~minimum_range_m', 0.0))
        self.maximum_range = float(rospy.get_param('~maximum_range_m', 10.0))
        self.field_of_view = float(rospy.get_param('~field_of_view_rad', 0.10))
        if not self.output_frame or not self.range_frame:
            raise ValueError('输出坐标系名称不能为空')
        if not (math.isfinite(self.ground_height)
                and math.isfinite(self.minimum_range)
                and math.isfinite(self.maximum_range)
                and 0.0 <= self.minimum_range < self.maximum_range):
            raise ValueError('仿真 ToF 参数无效')

        self.pose_pub = rospy.Publisher('task_pose', PoseStamped, queue_size=10)
        self.range_pub = rospy.Publisher('task_range', Range, queue_size=10)
        rospy.Subscriber('sim_pose', PoseStamped, self.on_pose, queue_size=10)

    def on_pose(self, message):
        """保留仿真时间戳和位姿数值，只规范 frame_id 并补充离地距离。"""
        position = message.pose.position
        orientation = message.pose.orientation
        values = [position.x, position.y, position.z,
                  orientation.x, orientation.y, orientation.z, orientation.w]
        if not all(math.isfinite(value) for value in values):
            rospy.logwarn_throttle(2.0, '忽略包含非有限数值的仿真位姿')
            return

        pose = copy.deepcopy(message)
        pose.header.frame_id = self.output_frame
        if pose.header.stamp.to_sec() <= 0.0:
            pose.header.stamp = rospy.Time.now()
        self.pose_pub.publish(pose)

        distance = position.z - self.ground_height
        distance = min(self.maximum_range, max(self.minimum_range, distance))
        measurement = Range()
        measurement.header.stamp = pose.header.stamp
        measurement.header.frame_id = self.range_frame
        measurement.radiation_type = Range.INFRARED
        measurement.field_of_view = self.field_of_view
        measurement.min_range = self.minimum_range
        measurement.max_range = self.maximum_range
        measurement.range = distance
        self.range_pub.publish(measurement)


if __name__ == '__main__':
    rospy.init_node('rmtt_simulator_adapter')
    try:
        SimulatorAdapter()
        rospy.spin()
    except (ValueError, TypeError) as error:
        rospy.logfatal('仿真适配器启动失败：%s', error)
