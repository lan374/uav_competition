"""任务主控与导航控制器共用的坐标和几何工具。"""
import math
import numpy as np
from tf.transformations import euler_from_quaternion, quaternion_from_euler
from geometry_msgs.msg import PoseStamped


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def pose_values(msg):
    p, q = msg.pose.position, msg.pose.orientation
    values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
    if not np.all(np.isfinite(values)) or abs(np.linalg.norm(values[3:]) - 1.0) > 0.05:
        raise ValueError('位姿包含非有限数值或非法四元数')
    return np.array(values[:3]), euler_from_quaternion(values[3:])[2]


def waypoint(x, y, z, yaw, frame, stamp):
    msg = PoseStamped()
    msg.header.frame_id, msg.header.stamp = frame, stamp
    msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = float(x), float(y), float(z)
    q = quaternion_from_euler(0, 0, yaw)
    msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = q
    return msg


def fresh(stamp, now, timeout):
    age = (now - stamp).to_sec()
    return stamp.to_sec() > 0 and 0 <= age <= timeout


def point_segment_distance(p, a, b):
    p, a, b = (np.asarray(v, dtype=float) for v in (p, a, b))
    v = b - a
    t = np.clip(np.dot(p - a, v) / max(np.dot(v, v), 1e-12), 0, 1)
    return float(np.linalg.norm(p - (a + t * v)))
