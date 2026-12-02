#!/usr/bin/env python3
"""把 Empty 起降指令转换成 hector_quadrotor 的竖直速度指令。"""

import math
import threading

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Empty


class TakeoffLandAdapter:
    """使用定时器发送有限时长的起降速度，不阻塞 ROS 回调线程。"""

    def __init__(self):
        self.takeoff_speed = float(rospy.get_param('~takeoff_speed', 0.40))
        self.takeoff_duration = float(rospy.get_param('~takeoff_duration_s', 3.0))
        self.land_speed = float(rospy.get_param('~land_speed', -0.50))
        self.land_duration = float(rospy.get_param('~land_duration_s', 10.0))
        self.control_rate = float(rospy.get_param('~control_rate_hz', 20.0))
        values = [self.takeoff_speed, self.takeoff_duration, self.land_speed,
                  self.land_duration, self.control_rate]
        if not all(math.isfinite(value) for value in values):
            raise ValueError('起降桥接参数包含非有限数值')
        if (self.takeoff_speed <= 0.0 or self.land_speed >= 0.0
                or self.takeoff_duration <= 0.0 or self.land_duration <= 0.0
                or self.control_rate <= 0.0):
            raise ValueError('起降速度方向、持续时间或控制频率无效')

        self.lock = threading.RLock()
        self.mode = None
        self.started_at = rospy.Time(0)
        self.zero_pending = False
        self.velocity_pub = rospy.Publisher('driver_cmd_vel', Twist, queue_size=1)
        rospy.Subscriber('driver_takeoff', Empty, self.on_takeoff, queue_size=1)
        rospy.Subscriber('driver_land', Empty, self.on_land, queue_size=1)
        self.timer = rospy.Timer(
            rospy.Duration(1.0 / self.control_rate), self.on_timer
        )
        rospy.on_shutdown(self.stop)

    def begin(self, mode):
        with self.lock:
            # 降落具有最高优先级；降落过程中不接受新的起飞指令。
            if self.mode == 'land' and mode == 'takeoff':
                rospy.logwarn('降落进行中，忽略起飞请求')
                return
            self.mode = mode
            self.started_at = rospy.Time.now()
            self.zero_pending = True
            rospy.loginfo('仿真%s桥接开始', '起飞' if mode == 'takeoff' else '降落')
            self.publish_active_command()

    def on_takeoff(self, _message):
        self.begin('takeoff')

    def on_land(self, _message):
        self.begin('land')

    def publish_active_command(self):
        command = Twist()
        command.linear.z = self.takeoff_speed if self.mode == 'takeoff' else self.land_speed
        self.velocity_pub.publish(command)

    def on_timer(self, _event):
        with self.lock:
            if self.mode is None:
                return
            now = rospy.Time.now()
            elapsed = (now - self.started_at).to_sec()
            if elapsed < 0.0:
                # Gazebo 重置仿真时间后从当前时刻重新计时。
                self.started_at = now
                elapsed = 0.0
            duration = self.takeoff_duration if self.mode == 'takeoff' else self.land_duration
            if elapsed < duration:
                self.publish_active_command()
                return
            finished_mode = self.mode
            self.mode = None
            if self.zero_pending:
                self.velocity_pub.publish(Twist())
                self.zero_pending = False
            rospy.loginfo('仿真%s桥接结束', '起飞' if finished_mode == 'takeoff' else '降落')

    def stop(self):
        with self.lock:
            if self.velocity_pub is not None:
                self.velocity_pub.publish(Twist())
            self.mode = None
            self.zero_pending = False


if __name__ == '__main__':
    rospy.init_node('takeoff_land_adapter')
    try:
        TakeoffLandAdapter()
        rospy.spin()
    except (ValueError, TypeError) as error:
        rospy.logfatal('仿真起降桥接启动失败：%s', error)
