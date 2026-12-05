#!/usr/bin/env python3
"""Follow /pose in the Gazebo world, commanding only the ground vehicle."""
import math

import rospy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry


def follow_command(target, position, yaw, max_speed, turn_gain, stop_distance):
    dx, dy = target[0] - position[0], target[1] - position[1]
    distance = math.hypot(dx, dy)
    if distance <= stop_distance:
        return 0.0, 0.0
    error = math.atan2(math.sin(math.atan2(dy, dx) - yaw),
                       math.cos(math.atan2(dy, dx) - yaw))
    # Convert the world target to the car's heading before driving forward.
    speed = min(max_speed, 0.5 * distance) * max(0.0, math.cos(error))
    return speed, max(-1.5, min(1.5, turn_gain * error))


class GroundFollower:
    def __init__(self):
        self.target = None
        self.car = None
        self.max_speed = rospy.get_param("~max_speed", 0.3)
        self.turn_gain = rospy.get_param("~turn_gain", 4.0)
        self.stop_distance = rospy.get_param("~stop_distance", 0.15)
        self.pub = rospy.Publisher("/tianbot_mini/cmd_vel", Twist, queue_size=1)
        rospy.Subscriber("/pose", PoseStamped, self.on_pose, queue_size=1)
        rospy.Subscriber("/tianbot_mini/odom", Odometry, self.on_odom, queue_size=1)
        rospy.on_shutdown(lambda: self.pub.publish(Twist()))
        rospy.loginfo("Ground follower waiting for /pose and /tianbot_mini/odom")

    def on_pose(self, msg):
        # Retain the last target so the car can finish after the drone lands.
        self.target = (msg.pose.position.x, msg.pose.position.y)

    def on_odom(self, msg):
        pose = msg.pose.pose
        q = pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        self.car = ((pose.position.x, pose.position.y), yaw)

    def run(self):
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            target, car = self.target, self.car
            command = Twist()
            if target is not None and car is not None:
                command.linear.x, command.angular.z = follow_command(
                    target, car[0], car[1], self.max_speed,
                    self.turn_gain, self.stop_distance)
            self.pub.publish(command)
            rate.sleep()


if __name__ == "__main__":
    rospy.init_node("ground_follow")
    GroundFollower().run()
