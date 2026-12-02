#!/usr/bin/env python3
"""四状态任务主控，也是自主飞行指令的唯一出口。"""
import copy
import json
import math
import threading
from collections import deque
import numpy as np
import rospy
from geometry_msgs.msg import PoseArray, PoseStamped, Twist, TwistStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import Range
from std_msgs.msg import Empty, String, UInt64
from std_srvs.srv import Trigger, TriggerResponse
from rmtt_navigation.geometry import fresh, pose_values, waypoint, wrap
from rmtt_navigation.planner import Planner
from rmtt_navigation.msg import RoutePath, NavigationCommand, NavigationStatus
from rmtt_mission.observations import GateObservations


class Mission:
    ACTIVE = ('TAKEOFF', 'RECOGNIZE', 'CROSS', 'LAND')

    def __init__(self):
        self.settings = rospy.get_param('~')
        self.cfg = self._normalize_settings(self.settings)
        self.shared_namespace = rospy.get_namespace().rstrip('/')
        self.navigation_settings = rospy.get_param(
            self.shared_namespace + '/navigation', {})
        self.perception_settings = rospy.get_param(
            self.shared_namespace + '/perception', {})
        self.lock = threading.RLock()
        # 规划可能持续数百毫秒；传感器锁独立，保证位姿和 ToF 回调不会被主状态机阻塞。
        self.sensor_lock = threading.RLock()
        self.state, self.phase, self.reason = 'IDLE', '', ''
        self.pose = self.range = self.command = None
        self.pose_history = deque(maxlen=300)
        self.nav = {'route': 0, 'status': 'idle', 'stamp': 0}
        self.nav_received = rospy.Time(0)
        self.route = 0
        self.route_sent = rospy.Time(0)
        self.nav_active = False
        self.flight_owned = False
        self.landed_since = None
        self.observations = GateObservations(self.cfg)
        self.gate = None
        self.path_pub = rospy.Publisher('navigation/path', RoutePath, queue_size=1)
        self.cancel_pub = rospy.Publisher('navigation/cancel', UInt64, queue_size=1)
        self.status_pub = rospy.Publisher('mission/status', String, queue_size=1, latch=True)
        self.preview_pub = rospy.Publisher('mission/command_preview', TwistStamped, queue_size=1)
        self.velocity_pub = self.takeoff_pub = self.land_pub = None
        if self.cfg.get('enable_flight', False):
            self.velocity_pub = rospy.Publisher('driver_cmd_vel', Twist, queue_size=1)
            self.takeoff_pub = rospy.Publisher('driver_takeoff', Empty, queue_size=1)
            self.land_pub = rospy.Publisher('driver_land', Empty, queue_size=1)
        rospy.Subscriber('pose', PoseStamped, self.on_pose, queue_size=1)
        rospy.Subscriber('range', Range, self.on_range, queue_size=1)
        rospy.Subscriber('navigation/command', NavigationCommand, self.on_command, queue_size=1)
        rospy.Subscriber('navigation/status', NavigationStatus, self.on_nav, queue_size=1)
        rospy.Subscriber('perception/gate_candidates', PoseArray, self.on_gate, queue_size=1)
        rospy.Service('~start', Trigger, self.start)
        rospy.Service('~abort', Trigger, self.abort_service)
        rospy.Service('~land_now', Trigger, self.land_service)
        self.timer = rospy.Timer(rospy.Duration(0.05), self.tick)
        rospy.on_shutdown(self.shutdown)

    @staticmethod
    def _normalize_settings(settings):
        """把分组 YAML 转成节点内部使用的完整参数名。"""
        flight = settings['flight']
        gate = settings['gate']
        stage = settings['perception_stage']
        confirmation = stage['confirmation']
        map_settings = settings['map']
        bounds = map_settings['bounds']
        validation = settings['validation']
        state_timeout = validation['state_timeout_s']

        def point_values(point):
            return [point['x_m'], point['y_m'], point['yaw_rad']]

        return {
            'enable_flight': settings.get('enable_flight', False),
            'site_configured': settings['system']['site_configured'],
            'map_frame': settings['frames']['map_frame'],
            'flight_height': flight['fixed_height_m'],
            'vehicle_radius': flight['vehicle_radius_m'],
            'vehicle_half_height': flight['vehicle_half_height_m'],
            'clearance': flight['safety_clearance_m'],
            'takeoff_wait': flight['takeoff_wait_s'],
            'landed_range': flight['landed_tof_threshold_m'],
            'landed_hold': flight['landed_hold_s'],
            'takeoff': point_values(settings['task_points']['takeoff']),
            'landing': point_values(settings['task_points']['landing']),
            'gate_inner_radius': gate['inner_radius_m'],
            'gate_outer_radius': gate['outer_radius_m'],
            'gate_before': gate['approach_distance_m'],
            'gate_after': gate['departure_distance_m'],
            'gate_height_tolerance': gate['height_tolerance_m'],
            'use_explore_perception': stage['use_explore_perception'],
            'scan_step': stage['rotate_scan']['yaw_step_rad'],
            'scan_dwell': stage['rotate_scan']['dwell_s'],
            'observation_points': [
                [point['x_m'], point['y_m']]
                for point in stage['explore_path']['points']
            ],
            'search_exclusions': [
                {'x': zone['x_m'], 'y': zone['y_m'], 'radius': zone['radius_m']}
                for zone in stage['explore_path']['search_exclusion_zones']
            ],
            'gate_confirm_frames': confirmation['required_frames'],
            'gate_observation_window': confirmation['observation_window_s'],
            'gate_observation_gap': confirmation['latest_observation_timeout_s'],
            'observation_pose_slop': confirmation['image_pose_time_slop_s'],
            'gate_association_distance': confirmation['association_distance_m'],
            'gate_association_yaw': confirmation['association_yaw_rad'],
            'gate_position_std': confirmation['max_position_std_m'],
            'gate_yaw_std': confirmation['max_yaw_std_rad'],
            'ambiguity_baseline': confirmation['ambiguity_baseline_m'],
            'map': {
                'bounds': [bounds['x_min_m'], bounds['x_max_m'],
                           bounds['y_min_m'], bounds['y_max_m']],
                'resolution': map_settings['grid_resolution_m'],
                'obstacles': [
                    {'x': obstacle['x_m'], 'y': obstacle['y_m'],
                     'radius': obstacle['radius_m']}
                    for obstacle in map_settings.get('obstacles', [])
                ],
            },
            'start_position_tolerance': validation['start_position_tolerance_m'],
            'pose_timeout': validation['pose_timeout_s'],
            'require_pose_before_takeoff': validation.get('require_pose_before_takeoff', True),
            'range_timeout': validation['tof_timeout_s'],
            'navigation_timeout': validation['navigation_timeout_s'],
            'state_timeouts': {
                'TAKEOFF': state_timeout['takeoff'],
                'RECOGNIZE': state_timeout['recognize'],
                'CROSS': state_timeout['cross'],
                'LAND': state_timeout['land'],
            },
        }

    def on_pose(self, msg):
        with self.sensor_lock:
            try:
                pose_values(msg)
                if msg.header.frame_id == self.cfg['map_frame']:
                    self.pose = msg
                    self.pose_history.append(msg)
            except ValueError:
                pass

    def on_range(self, msg):
        with self.sensor_lock:
            if math.isfinite(msg.range) and msg.min_range <= msg.range <= msg.max_range:
                self.range = msg

    def on_command(self, msg):
        with self.lock:
            values = [msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z, msg.twist.angular.z]
            if msg.header.frame_id == 'base_link' and np.all(np.isfinite(values)):
                self.command = msg

    def on_nav(self, msg):
        with self.lock:
            self.nav = {'route': msg.route_id, 'status': msg.status, 'stamp': msg.header.stamp.to_sec()}
            self.nav_received = msg.header.stamp

    def on_gate(self, msg):
        with self.lock:
            if self.state != 'RECOGNIZE' or self.pose is None or msg.header.frame_id != self.cfg['map_frame']:
                return
            now = rospy.Time.now()
            if (not self.reached(now) or
                    not fresh(msg.header.stamp, now, self.cfg['gate_observation_gap'])):
                return
            with self.sensor_lock:
                pose_history = list(self.pose_history)
            if not pose_history:
                return
            observer = min(pose_history, key=lambda p: abs((p.header.stamp - msg.header.stamp).to_sec()))
            if abs((observer.header.stamp - msg.header.stamp).to_sec()) > self.cfg['observation_pose_slop']:
                return
            candidates = []
            for pose in msg.poses:
                wrapped = PoseStamped()
                wrapped.pose = pose
                try:
                    center, yaw = pose_values(wrapped)
                    if abs(center[2] - self.cfg['flight_height']) <= self.cfg['gate_height_tolerance']:
                        candidates.append((center, yaw))
                except ValueError:
                    pass
            self.observations.add(msg.header.stamp.to_sec(), candidates, pose_values(observer)[0])

    def planner(self, search=False, gate=False):
        m = self.cfg['map']
        obstacles = list(m['obstacles']) + (list(self.cfg['search_exclusions']) if search else [])
        walls = []
        if gate and self.gate is not None:
            center, yaw = self.gate
            tangent = np.array([-math.sin(yaw), math.cos(yaw)])
            radius = self.cfg['gate_outer_radius']
            walls.append({'a': center[:2] - radius * tangent, 'b': center[:2] + radius * tangent, 'radius': 0.02})
        return Planner(m['bounds'], m['resolution'], obstacles,
                       self.cfg['vehicle_radius'] + self.cfg['clearance'], walls,
                       algorithm=self.navigation_settings.get('planner', {}).get(
                           'algorithm', 'python_robotics_astar'),
                       python_robotics_root=self.navigation_settings.get('planner', {}).get(
                           'python_robotics_root', ''),
                       allow_diagonal_motion=self.navigation_settings.get(
                           'planner', {}).get('allow_diagonal_motion', False))

    def validate_start(self, now):
        # 重新读取同一命名空间下的兄弟节点参数，避免依赖节点启动先后顺序。
        self.navigation_settings = rospy.get_param(
            self.shared_namespace + '/navigation', {})
        self.perception_settings = rospy.get_param(
            self.shared_namespace + '/perception', {})
        if not self.cfg['enable_flight']:
            raise ValueError('Flight output is disabled; set enable_flight:=true')
        if not self.cfg['site_configured']:
            raise ValueError('Complete the site measurements and set system/site_configured to true')
        if self.state not in ('IDLE', 'COMPLETE'):
            raise ValueError('Mission is active or aborted; restarting while potentially airborne is not allowed')
        if self.cfg['require_pose_before_takeoff']:
            self.validate_takeoff_pose(now)
        if self.range is None or not fresh(self.range.header.stamp, now, self.cfg['range_timeout']) or self.range.range > self.cfg['landed_range']:
            raise ValueError('A fresh bottom ToF reading confirming ground proximity is required before takeoff')
        if not fresh(self.nav_received, now, self.cfg['navigation_timeout']):
            raise ValueError('No navigation heartbeat received')
        if min(self.takeoff_pub.get_num_connections(), self.land_pub.get_num_connections(), self.velocity_pub.get_num_connections()) == 0:
            raise ValueError('Driver must subscribe to cmd_vel, takeoff, and land')
        perception = self.perception_settings
        controller = self.navigation_settings
        perception_gate = perception.get('target', {}).get('gate', {})
        expected_values = (
            ('center_height_m', self.cfg['flight_height']),
            ('inner_radius_m', self.cfg['gate_inner_radius']),
            ('outer_radius_m', self.cfg['gate_outer_radius']),
        )
        for key, expected in expected_values:
            if abs(float(perception_gate.get(key, float('inf'))) - expected) > 1e-6:
                raise ValueError('Mission and perception parameters differ: target/gate/' + key)
        if (controller.get('frames', {}).get('map_frame') != self.cfg['map_frame'] or
                perception.get('frames', {}).get('map_frame') != self.cfg['map_frame']):
            raise ValueError('Mission, navigation, and perception map frame names do not match')
        max_path_error = controller.get('safety', {}).get('max_path_deviation_m', float('inf'))
        if max_path_error >= self.cfg['clearance']:
            raise ValueError('Safety clearance must exceed the maximum navigation path deviation')
        # Without ground localization, preflight geometry uses the configured
        # takeoff point. The measured position is checked before any route is sent.
        p = np.asarray(self.cfg['takeoff'])
        if self.pose is not None and fresh(self.pose.header.stamp, now, self.cfg['pose_timeout']):
            self.validate_takeoff_pose(now)
            p, _ = pose_values(self.pose)
        if self.cfg['gate_inner_radius'] <= math.hypot(self.cfg['vehicle_radius'], self.cfg['vehicle_half_height']) + self.cfg['clearance']:
            raise ValueError('Gate opening is too small for the vehicle envelope and safety clearance')
        if min(self.cfg['gate_before'], self.cfg['gate_after']) <= self.cfg['vehicle_radius'] + self.cfg['clearance'] + 0.02:
            raise ValueError('Approach or departure point is too close to the gate plane')
        base_planner = self.planner()
        if not base_planner.clear(p[:2], self.cfg['takeoff'][:2]):
            raise ValueError('Path from the current position to the takeoff hold point is in collision')
        if self.cfg['use_explore_perception']:
            search = self.planner(search=True)
            points = self.cfg['observation_points']
            if not points or not self.cfg['search_exclusions']:
                raise ValueError('Exploration requires observation points and search exclusion zones')
            previous = p[:2]
            for point in points:
                search.plan(previous, point)
                previous = point
        self.planner().plan(self.cfg['landing'][:2], self.cfg['landing'][:2])

    def validate_takeoff_pose(self, now):
        if self.pose is None or not fresh(self.pose.header.stamp, now, self.cfg['pose_timeout']):
            raise ValueError('No fresh pose in the configured map frame')
        p, _ = pose_values(self.pose)
        if np.linalg.norm(p[:2] - self.cfg['takeoff'][:2]) > self.cfg['start_position_tolerance']:
            raise ValueError('Measured takeoff position is too far from the configured takeoff point')
        if not self.planner().clear(p[:2], self.cfg['takeoff'][:2]):
            raise ValueError('Path from the current position to the takeoff hold point is in collision')

    def start(self, _):
        with self.lock:
            try:
                now = rospy.Time.now()
                self.validate_start(now)
                self.observations.reset()
                self.gate = None
                self.flight_owned = True
                self.stop_navigation()
                self.transition('TAKEOFF', 'wait')
                self.takeoff_pub.publish(Empty())
                return TriggerResponse(success=True, message='Takeoff command published to the driver; mission started')
            except (ValueError, KeyError, TypeError) as exc:
                return TriggerResponse(success=False, message=str(exc))

    def transition(self, state, phase):
        previous_state, previous_phase = self.state, self.phase
        self.state, self.phase = state, phase
        self.state_since = rospy.Time.now()
        self.dwell_since = None
        self.reason = ''
        rospy.loginfo(
            '[任务状态] %s/%s -> %s/%s',
            previous_state, previous_phase or '-', state, phase or '-'
        )

    def stop_navigation(self):
        self.nav_active = False
        self.command = None
        self.cancel_pub.publish(UInt64(data=self.route))
        if self.flight_owned and self.velocity_pub:
            self.velocity_pub.publish(Twist())

    def abort(self, reason):
        self.stop_navigation()
        self.state, self.phase, self.reason = 'ABORTED', 'hold', reason
        rospy.logerr('任务已中止：%s', reason)

    def abort_service(self, _):
        with self.lock:
            if not self.flight_owned:
                return TriggerResponse(success=False, message='No flight is currently controlled by this mission')
            self.abort('Operator requested abort')
            return TriggerResponse(success=True, message='Zero velocity requested; call land_now to request landing')

    def land_service(self, _):
        with self.lock:
            if not self.flight_owned or self.land_pub is None:
                return TriggerResponse(success=False, message='No flight is currently controlled by this mission')
            self.begin_descent()
            return TriggerResponse(success=True, message='Landing at the current position requested through the driver')

    def route_to(self, target, yaw, search=False, gate=False):
        p, _ = pose_values(self.pose)
        path = self.planner(search=search, gate=gate).plan(p[:2], target)
        self.send_route([(x, y, self.cfg['flight_height'], yaw) for x, y in path[1:]])

    def send_route(self, points):
        self.stop_navigation()
        now = rospy.Time.now()
        self.route += 1
        path = Path()
        path.header.stamp, path.header.frame_id = now, self.cfg['map_frame']
        path.poses = [waypoint(*p, self.cfg['map_frame'], now) for p in points]
        self.command = None
        self.route_sent, self.nav_active = now, True
        self.dwell_since = None
        self.path_pub.publish(RoutePath(route_id=self.route, path=path))
        current, current_yaw = pose_values(self.pose)
        waypoint_summary = '; '.join(
            '#{}(x={:+.3f}, y={:+.3f}, z={:+.3f}, yaw={:+.2f}°)'.format(
                index + 1, point[0], point[1], point[2], math.degrees(point[3])
            )
            for index, point in enumerate(points)
        )
        rospy.loginfo(
            '[航点发布] route=%d | current=(x=%+.3f, y=%+.3f, z=%+.3f, yaw=%+.2f°) | %s',
            self.route, current[0], current[1], current[2],
            math.degrees(current_yaw), waypoint_summary or '无航点'
        )

    def reached(self, now):
        return (self.nav_active and self.nav['route'] == self.route and self.nav['status'] == 'reached'
                and fresh(self.nav_received, now, self.cfg['navigation_timeout']))

    def hold_elapsed(self, now):
        if not self.reached(now):
            self.dwell_since = None
            return False
        self.dwell_since = self.dwell_since or now
        return (now - self.dwell_since).to_sec() >= self.cfg['scan_dwell']

    def begin_search(self):
        self.transition('RECOGNIZE', 'travel')
        self.observation_index, self.scan_index = 0, 0
        self.scan_yaw = pose_values(self.pose)[1]
        if self.cfg['use_explore_perception']:
            self.route_to(self.cfg['observation_points'][0], self.scan_yaw, search=True)
        else:
            position, _ = pose_values(self.pose)
            self.send_route([(position[0], position[1], self.cfg['flight_height'], self.scan_yaw)])

    def search_step(self, now):
        if not self.hold_elapsed(now):
            return
        confirmed = self.observations.confirmed(now.to_sec())
        if confirmed is not None:
            self.prepare_crossing(confirmed)
            return
        p, yaw = pose_values(self.pose)
        if self.phase == 'travel':
            self.phase, self.scan_index, self.scan_yaw = 'scan', 0, yaw
        self.scan_index += 1
        total_scan_steps = max(1, int(math.ceil(2 * math.pi / self.cfg['scan_step'])))
        if self.scan_index <= total_scan_steps:
            self.phase = 'scan'
            target_yaw = wrap(
                self.scan_yaw + 2.0 * math.pi * self.scan_index / total_scan_steps
            )
            self.send_route([(p[0], p[1], self.cfg['flight_height'], target_yaw)])
            return
        self.observation_index += 1
        if not self.cfg['use_explore_perception']:
            self.abort('原地旋转一周后仍未得到唯一、稳定的圆框位姿')
            return
        points = self.cfg['observation_points']
        if self.observation_index >= len(points):
            self.abort('探索路径已走完，仍未得到唯一、稳定的圆框位姿')
            return
        self.phase, self.scan_index = 'travel', 0
        self.route_to(points[self.observation_index], yaw, search=True)

    def prepare_crossing(self, gate):
        center, yaw = gate
        p, _ = pose_values(self.pose)
        normal = np.array([math.cos(yaw), math.sin(yaw)])
        if np.dot(normal, center[:2] - p[:2]) < 0:
            yaw = wrap(yaw + math.pi)
            normal = -normal
        if abs(center[2] - self.cfg['flight_height']) + math.hypot(self.cfg['vehicle_radius'], self.cfg['vehicle_half_height']) + self.cfg['clearance'] >= self.cfg['gate_inner_radius']:
            raise ValueError('圆心高度估计误差导致剩余穿框净空不足')
        self.gate = (center.copy(), yaw)
        self.before = center[:2] - self.cfg['gate_before'] * normal
        self.after = center[:2] + self.cfg['gate_after'] * normal
        rospy.loginfo(
            '[圆框确认] center=(x=%+.3f, y=%+.3f, z=%+.3f) | yaw=%+.2f° | '
            'before=(%+.3f, %+.3f) | after=(%+.3f, %+.3f)',
            center[0], center[1], center[2], math.degrees(yaw),
            self.before[0], self.before[1], self.after[0], self.after[1]
        )
        if not self.planner().clear(self.before, self.after):
            raise ValueError('穿框直线与配置障碍物或地图边界相交')
        # 进入穿框前，先确认框后点到降落点存在可行路径。
        self.planner(gate=True).plan(self.after, self.cfg['landing'][:2])
        self.transition('CROSS', 'approach')
        self.route_to(self.before, yaw, gate=True)

    def begin_descent(self):
        self.stop_navigation()
        self.transition('LAND', 'descend')
        self.landed_since = None
        self.land_pub.publish(Empty())

    def advance(self, now):
        p, _ = pose_values(self.pose) if self.pose else (None, None)
        if self.state == 'TAKEOFF':
            if self.phase == 'wait' and (now - self.state_since).to_sec() >= self.cfg['takeoff_wait']:
                if self.pose is None or not fresh(self.pose.header.stamp, now, self.cfg['pose_timeout']):
                    return
                self.validate_takeoff_pose(now)
                self.phase = 'height'
                x, y, yaw = self.cfg['takeoff']
                self.send_route([(x, y, self.cfg['flight_height'], yaw)])
            elif self.phase == 'height' and self.reached(now):
                self.begin_search()
        elif self.state == 'RECOGNIZE':
            self.search_step(now)
        elif self.state == 'CROSS' and self.reached(now):
            center, yaw = self.gate
            if self.phase == 'approach':
                # 使用实际位置复核穿框净空，不能只相信规划中的框前点。
                normal = np.array([math.cos(yaw), math.sin(yaw)])
                offset = p[:2] - center[:2]
                side_error = abs(normal[0] * offset[1] - normal[1] * offset[0])
                envelope = math.hypot(self.cfg['vehicle_radius'] + side_error,
                                      self.cfg['vehicle_half_height'] + abs(p[2] - center[2]))
                if envelope + self.cfg['clearance'] >= self.cfg['gate_inner_radius']:
                    raise ValueError('框前点的实际对准误差已超过圆框净空')
                if not self.planner().clear(p[:2], self.after):
                    raise ValueError('从实际位置到框后点的穿框线段存在碰撞')
                self.phase = 'through'
                # 框前点、圆心和框后点共线；穿越时连续飞到框后点，
                # 不在圆心位置停稳。
                self.send_route([(self.after[0], self.after[1], self.cfg['flight_height'], yaw)])
            else:
                normal = np.array([math.cos(yaw), math.sin(yaw)])
                if np.dot(p[:2] - center[:2], normal) <= self.cfg['vehicle_radius'] + self.cfg['clearance']:
                    raise ValueError('无人机机体尚未完全离开圆框平面')
                self.transition('LAND', 'travel')
                self.route_to(self.cfg['landing'][:2], self.cfg['landing'][2], gate=True)
        elif self.state == 'LAND':
            if self.phase == 'travel' and self.reached(now):
                self.begin_descent()
            elif self.phase == 'descend':
                low = (self.range is not None and fresh(self.range.header.stamp, now, self.cfg['range_timeout'])
                       and self.range.range <= self.cfg['landed_range'])
                self.landed_since = (self.landed_since or now) if low else None
                if self.landed_since and (now - self.landed_since).to_sec() >= self.cfg['landed_hold']:
                    self.transition('COMPLETE', 'ground_range_confirmed')
                    self.flight_owned = False

    def forward_command(self, now):
        output = TwistStamped()
        output.header.stamp, output.header.frame_id = now, 'base_link'
        if self.state in self.ACTIVE and self.nav_active and self.command is not None and self.command.route_id == self.route:
            if fresh(self.command.header.stamp, now, self.cfg['navigation_timeout']):
                output.twist = copy.deepcopy(self.command.twist)
        self.preview_pub.publish(output)
        if self.flight_owned and self.velocity_pub:
            # 原有遥控和跟踪样例都将 geometry_msgs/Twist 直接发布到 cmd_vel，
            # 因此这里保持同一数值接口，不增加未经文档支持的比例换算。
            driver = copy.deepcopy(output.twist)
            if not ((self.state == 'LAND' and self.phase == 'descend') or
                    (self.state == 'TAKEOFF' and self.phase == 'wait')):
                self.velocity_pub.publish(driver)

    def tick(self, _):
        with self.lock:
            now = rospy.Time.now()
            try:
                if self.state in self.ACTIVE:
                    if (now - self.state_since).to_sec() > self.cfg['state_timeouts'][self.state]:
                        raise ValueError('Mission state timed out: ' + self.state)
                    descending = self.state == 'LAND' and self.phase == 'descend'
                    waiting_for_takeoff_pose = (self.state == 'TAKEOFF' and self.phase == 'wait'
                                               and not self.cfg['require_pose_before_takeoff'])
                    if not descending and not waiting_for_takeoff_pose and (self.pose is None or not fresh(self.pose.header.stamp, now, self.cfg['pose_timeout'])):
                        pose_stamp = 0.0 if self.pose is None else self.pose.header.stamp.to_sec()
                        raise ValueError(
                            '定位缺失、过期或时间戳来自未来：now={:.3f}, pose={:.3f}, age={:.3f}'
                            .format(now.to_sec(), pose_stamp, now.to_sec() - pose_stamp)
                        )
                    if self.nav_active and (now - self.route_sent).to_sec() > self.cfg['navigation_timeout']:
                        if self.nav['route'] != self.route or not fresh(self.nav_received, now, self.cfg['navigation_timeout']):
                            raise ValueError('导航路径确认或心跳丢失')
                        if self.nav['status'] not in ('active', 'reached'):
                            raise ValueError('导航失败：' + self.nav['status'])
                        if self.command is None or self.command.route_id != self.route or not fresh(self.command.header.stamp, now, self.cfg['navigation_timeout']):
                            raise ValueError('导航控制指令流丢失')
                    self.advance(now)
                    # advance 可能执行规划；之后重新取得仿真时间，避免发布旧时间戳。
                    now = rospy.Time.now()
            except (ValueError, KeyError, TypeError) as exc:
                if (self.state == 'TAKEOFF' and self.phase == 'wait'
                        and not self.cfg['require_pose_before_takeoff']):
                    # The driver has taken off, but autonomous navigation has not
                    # started. Request landing if localization never becomes usable.
                    self.begin_descent()
                    self.reason = str(exc)
                    rospy.logerr('Takeoff localization check failed; landing requested: %s', exc)
                else:
                    self.abort(str(exc))
            self.forward_command(now)
            self.status_pub.publish(String(data=json.dumps({'state': self.state, 'phase': self.phase,
                'route': self.route, 'reason': self.reason, 'stamp': now.to_sec()})))

    def shutdown(self):
        if self.flight_owned and self.velocity_pub:
            self.velocity_pub.publish(Twist())


if __name__ == '__main__':
    rospy.init_node('mission')
    Mission()
    rospy.spin()
