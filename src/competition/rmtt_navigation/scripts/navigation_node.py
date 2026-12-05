#!/usr/bin/env python3
"""跟踪 map 坐标系路径，只向任务主控发布机体系速度候选。"""
import math
import threading
import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import UInt64
from rmtt_navigation.msg import RoutePath, NavigationCommand, NavigationStatus
from rmtt_navigation.configuration import navigation_settings, competition_settings
from rmtt_navigation.geometry import fresh, pose_values, point_segment_distance, wrap


class Navigation:
    def __init__(self):
        raw = rospy.get_param('~')
        if 'hough_threshold' in raw.get('detection', {}):
            raw = competition_settings(raw)
        self.settings = raw
        if 'navigation' in self.settings:
            self.settings = navigation_settings(self.settings['navigation'], self.settings['frames']['map_frame'])
        self.cfg = self._normalize_settings(self.settings)
        self.map = raw.get('map')
        self.via_points = raw.get('carpet_navigation', {}).get('via_points_xy_m', [])
        self.radar_clearance = raw.get('navigation', {}).get('planner', {}).get('radar_clearance_m', 0.0)
        self.margin = (raw.get('flight', {}).get('vehicle_radius_m', 0.0) +
                       raw.get('flight', {}).get('safety_clearance_m', 0.0))
        self.lock = threading.RLock()
        self.pose = None
        self.path = None
        self.index = 0
        self.route_id = 0
        self.status = 'idle'
        self.settled = None
        self.cmd_pub = rospy.Publisher('navigation/command', NavigationCommand, queue_size=1)
        self.status_pub = rospy.Publisher('navigation/status', NavigationStatus, queue_size=1)
        rospy.Subscriber('pose', PoseStamped, self.on_pose, queue_size=1)
        rospy.Subscriber('navigation/path', RoutePath, self.on_path, queue_size=1)
        rospy.Subscriber('navigation/cancel', UInt64, self.on_cancel, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(1.0 / self.cfg['rate']), self.tick)

    @staticmethod
    def _normalize_settings(settings):
        """读取分组 YAML，并形成含义明确的内部参数。"""
        controller = settings['controller']
        gain = controller['proportional_gain']
        command_limit = controller['command_limit']
        tolerance = controller['arrival_tolerance']
        safety = settings['safety']
        return {
            'planar': controller.get('planar', False),
            'map_frame': settings['frames']['map_frame'],
            'rate': settings['loop']['control_rate_hz'],
            'kp_xy': gain['horizontal'],
            'kp_z': gain['vertical'],
            'kp_yaw': gain['yaw'],
            'max_xy_speed': command_limit.get('navigation_linear_xy', command_limit['linear_xy']),
            'max_z_speed': command_limit['linear_z'],
            'max_yaw_rate': command_limit['angular_z'],
            'position_tolerance': tolerance['horizontal_position_m'],
            'height_tolerance': tolerance['vertical_position_m'],
            'yaw_tolerance': tolerance['yaw_rad'],
            'settle_time': tolerance['settle_time_s'],
            'pose_timeout': safety['pose_timeout_s'],
            'max_path_error': safety['max_path_deviation_m'],
            'lookahead': controller.get('lookahead_m', 0.0),
        }

    def on_pose(self, msg):
        with self.lock:
            try:
                pose_values(msg)
                if msg.header.frame_id == self.cfg['map_frame']:
                    self.pose = msg
            except ValueError:
                pass

    def on_path(self, msg):
        with self.lock:
            self.route_id = msg.route_id
            msg = msg.path
            self.path, self.index, self.settled = msg, 0, None
            try:
                if self.route_id == 0 or msg.header.frame_id != self.cfg['map_frame'] or not msg.poses:
                    raise ValueError('Invalid route frame or empty route')
                for p in msg.poses:
                    if p.header.frame_id != self.cfg['map_frame']:
                        raise ValueError('Inconsistent waypoint frame')
                    pose_values(p)
                self.route_start = None
                self.arrival_stamp = None
                self.status = 'waiting_pose'
                if self.pose is not None and fresh(self.pose.header.stamp, rospy.Time.now(), self.cfg['pose_timeout']):
                    self.activate_route()
            except ValueError as exc:
                self.status = 'rejected'
                rospy.logwarn(str(exc))

    def activate_route(self):
        if self.route_start is None:
            self.segment_start = pose_values(self.pose)[0]
            self.route_start = self.segment_start.copy()
        self.status = 'active'

    def on_cancel(self, msg):
        with self.lock:
            if msg.data == self.route_id:
                self.status = 'cancelled'
                self.settled = None

    def tick(self, _):
        with self.lock:
            now = rospy.Time.now()
            cmd = NavigationCommand()
            cmd.header.stamp, cmd.header.frame_id = now, 'base_link'
            cmd.route_id = self.route_id
            if self.status in ('active', 'reached', 'recovering', 'waiting_pose', 'pose_lost'):
                if self.pose is None or not fresh(self.pose.header.stamp, now, self.cfg['pose_timeout']):
                    self.status = 'pose_lost'
                    self.settled = self.arrival_stamp = None
                else:
                    if self.status in ('waiting_pose', 'pose_lost'):
                        self.activate_route()
                    self.control(now, cmd)
            self.cmd_pub.publish(cmd)
            status = NavigationStatus()
            status.header.stamp = now
            status.route_id, status.status, status.waypoint_index = self.route_id, self.status, self.index
            self.status_pub.publish(status)

    def arrival_radius(self, target):
        radius = self.cfg['position_tolerance']
        if any(np.allclose(target[:2], point, rtol=0, atol=1e-6) for point in self.via_points):
            # Mandatory corner: reuse lookahead instead of the looser finish
            # tolerance. Each leg is a separate route, so it cannot be skipped.
            if self.cfg['lookahead'] > 0:
                radius = min(radius, self.cfg['lookahead'])
        return radius

    def control(self, now, cmd):
        if self.cfg['lookahead'] > 0:
            return self.control_continuous(now, cmd)
        p, yaw = pose_values(self.pose)
        target, target_yaw = pose_values(self.path.poses[self.index])
        if point_segment_distance(p[:2], self.segment_start[:2], target[:2]) > self.cfg['max_path_error']:
            self.status = 'path_deviation'
            return
        error, eyaw = target - p, wrap(target_yaw - yaw)
        reached = (np.linalg.norm(error[:2]) <= self.arrival_radius(target) and
                   (self.cfg['planar'] or (abs(error[2]) <= self.cfg['height_tolerance']
                                          and abs(eyaw) <= self.cfg['yaw_tolerance'])))
        if reached:
            self.settled = self.settled or now
            if (now - self.settled).to_sec() >= self.cfg['settle_time']:
                if self.index + 1 < len(self.path.poses):
                    self.segment_start = target
                    self.index += 1
                    self.settled = None
                    return
                self.status = 'reached'
        else:
            self.settled = None
            self.status = 'active'
        v = self.cfg['kp_xy'] * error[:2]
        v *= min(1.0, self.cfg['max_xy_speed'] / max(np.linalg.norm(v), 1e-9))
        cmd.twist.linear.x = float(math.cos(yaw) * v[0] + math.sin(yaw) * v[1])
        cmd.twist.linear.y = float(-math.sin(yaw) * v[0] + math.cos(yaw) * v[1])
        cmd.twist.linear.z = (0.0 if self.cfg['planar'] else
                             float(np.clip(self.cfg['kp_z'] * error[2], -self.cfg['max_z_speed'], self.cfg['max_z_speed'])))
        cmd.twist.angular.z = float(np.clip(self.cfg['kp_yaw'] * eyaw, -self.cfg['max_yaw_rate'], self.cfg['max_yaw_rate']))

    def segment_clear(self, a, b):
        """Check every proposed shortcut against the unchanged inflated map."""
        if self.map is None:
            return False
        bounds, margin = self.map['bounds'], self.margin
        for p in (a, b):
            if not (bounds['x_min_m'] + margin <= p[0] <= bounds['x_max_m'] - margin
                    and bounds['y_min_m'] + margin <= p[1] <= bounds['y_max_m'] - margin):
                return False
        return all(point_segment_distance((o['x_m'], o['y_m']), a, b) > o['radius_m'] + margin + self.radar_clearance
                   for o in self.map['obstacles'])

    def control_continuous(self, now, cmd):
        p, yaw = pose_values(self.pose)
        targets = [pose_values(w)[0] for w in self.path.poses]
        starts = [self.route_start] + targets[:-1]
        nearest = None
        for i in range(self.index, len(targets)):
            direction = targets[i][:2] - starts[i][:2]
            length2 = float(direction @ direction)
            t = float(np.clip((p[:2] - starts[i][:2]) @ direction / max(length2, 1e-12), 0, 1))
            projection = starts[i][:2] + t * direction
            key = (float(np.linalg.norm(p[:2] - projection)), -i)
            if nearest is None or key < nearest[0]:
                nearest = (key, i, projection)
        distance, self.index, projection = nearest[0][0], nearest[1], nearest[2]
        self.segment_start = starts[self.index]
        # March along the path, then pick the furthest collision-free carrot.
        # This passes intermediate corners without waiting or cutting obstacles.
        candidates = [projection]
        remaining, cursor = self.cfg['lookahead'], projection
        for endpoint in targets[self.index:]:
            vector = endpoint[:2] - cursor
            length = float(np.linalg.norm(vector))
            travel = min(remaining, length)
            if length > 1e-9:
                for fraction in np.linspace(0, travel / length, max(2, int(travel / 0.025) + 1))[1:]:
                    candidates.append(cursor + vector * fraction)
            remaining -= travel
            if remaining <= 1e-9:
                break
            cursor = endpoint[:2]
        carrot = next((c for c in reversed(candidates) if self.segment_clear(p[:2], c)), None)
        if carrot is None:
            self.status = 'replan'
            return
        final, final_yaw = pose_values(self.path.poses[-1])
        error, eyaw = final - p, wrap(final_yaw - yaw)
        reached = (np.linalg.norm(error[:2]) <= self.arrival_radius(final) and
                   (self.cfg['planar'] or (abs(error[2]) <= self.cfg['height_tolerance']
                                          and abs(eyaw) <= self.cfg['yaw_tolerance']))
                   and self.segment_clear(p[:2], final[:2]))
        self.status = 'recovering' if distance > self.cfg['max_path_error'] else 'active'
        if not reached:
            self.settled = None
        elif self.arrival_stamp != self.pose.header.stamp:
            if (self.arrival_stamp is not None and
                    not 0 < (self.pose.header.stamp - self.arrival_stamp).to_sec() <= self.cfg['pose_timeout']):
                self.settled = None
            self.arrival_stamp = self.pose.header.stamp
            self.settled = self.settled or self.pose.header.stamp
        if reached and self.settled is not None and (self.pose.header.stamp - self.settled).to_sec() >= self.cfg['settle_time']:
            self.status = 'reached'
        horizontal = carrot - p[:2]
        if np.linalg.norm(horizontal) > 1e-9:
            # Cruise on intermediate segments; slow continuously at the goal.
            speed = min(self.cfg['max_xy_speed'], self.cfg['kp_xy'] * np.linalg.norm(error[:2]))
            velocity = horizontal / np.linalg.norm(horizontal) * speed
            cmd.twist.linear.x = float(math.cos(yaw) * velocity[0] + math.sin(yaw) * velocity[1])
            cmd.twist.linear.y = float(-math.sin(yaw) * velocity[0] + math.cos(yaw) * velocity[1])
        cmd.twist.linear.z = (0.0 if self.cfg['planar'] else
                             float(np.clip(self.cfg['kp_z'] * error[2], -self.cfg['max_z_speed'], self.cfg['max_z_speed'])))
        cmd.twist.angular.z = float(np.clip(self.cfg['kp_yaw'] * eyaw, -self.cfg['max_yaw_rate'], self.cfg['max_yaw_rate']))


if __name__ == '__main__':
    rospy.init_node('navigation')
    Navigation()
    rospy.spin()
