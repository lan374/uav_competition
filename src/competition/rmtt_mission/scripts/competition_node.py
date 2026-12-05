#!/usr/bin/env python3
"""Two-stage real mission: image-based ring crossing, then carpet navigation."""
import copy
import json
import math
import threading
from collections import deque

import cv2
import numpy as np
import rospy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import Image, Imu, Range
from std_msgs.msg import String, Empty, UInt64
from std_srvs.srv import Trigger, TriggerResponse
from tf.transformations import quaternion_matrix, euler_from_quaternion

from rmtt_mission.configuration import resolve_settings, perception_settings
from rmtt_mission.heading_search import HeadingSearch
from rmtt_mission.visual_servo import VisualServo, clip, wrap, validate_competition_settings
from rmtt_perception.image_ring import RingImageDetector
from rmtt_navigation.geometry import fresh, pose_values, waypoint, point_segment_distance
from rmtt_navigation.planner import Planner
from rmtt_navigation.msg import RoutePath, NavigationCommand, NavigationStatus


class CompetitionMission:
    ACTIVE = ('RING', 'CARPET')

    def __init__(self):
        self.cfg = resolve_settings(rospy.get_param('~'))
        validate_competition_settings(self.cfg)
        self.visual = self.cfg['visual_servo']
        self.flight = self.cfg['flight']
        self.takeoff = self.cfg['takeoff']
        self.validation = self.cfg['validation']
        self.crossing = self.cfg['crossing']
        self.carpet = self.cfg['carpet_navigation']
        self.servo = VisualServo(self.visual, self.cfg['gate']['use_yaw'], self.cfg['gate']['fixed_yaw_rad'])
        perception = perception_settings(self.cfg)
        camera = self.cfg['camera']['calibration']
        self.detector = RingImageDetector(perception, camera)
        self.lock, self.sensor_lock, self.image_lock = threading.RLock(), threading.RLock(), threading.Lock()
        self.bridge = CvBridge()
        self.imu_history = deque(maxlen=100)
        self.pose = self.range = self.imu = self.observation = None
        self.image_stamp = rospy.Time(0)
        self.last_image_processed = 0.0
        self.ring_detection_after = None
        self.pending_image = None
        self.target_lock_count = 0
        self.target_lock_stamp = None
        self.target_track_id = None
        self.forward_since = None
        self.forward_time = self.blind_time = 0.0
        self.motion_stamp = None
        self.was_forward = self.was_blind = self.blind_allowed = False
        self.pose_acquire_since = None
        self.image_reason = 'Waiting for a camera image'
        self.state, self.phase, self.reason = 'IDLE', '', ''
        self.flight_owned = False
        self.route, self.nav_active = 0, False
        self.nav = None
        self.command = None
        self.last_pose_stamp = None
        self.stable_poses = 0
        self.previous_pose = None
        self.path_pub = rospy.Publisher('navigation/path', RoutePath, queue_size=1)
        self.cancel_pub = rospy.Publisher('navigation/cancel', UInt64, queue_size=1)
        self.status_pub = rospy.Publisher('mission/status', String, queue_size=1, latch=True)
        self.feature_pub = rospy.Publisher('perception/image_features', String, queue_size=1)
        self.debug_pub = rospy.Publisher('perception/debug_image', Image, queue_size=1)
        self.preview_pub = rospy.Publisher('mission/command_preview', TwistStamped, queue_size=1)
        self.velocity_pub = self.takeoff_pub = self.land_pub = None
        if self.cfg.get('enable_flight', False):
            self.velocity_pub = rospy.Publisher('driver_cmd_vel', Twist, queue_size=1)
            self.takeoff_pub = rospy.Publisher('driver_takeoff', Empty, queue_size=1)
            self.land_pub = rospy.Publisher('driver_land', Empty, queue_size=1)
        rospy.Subscriber('pose', PoseStamped, self.on_pose, queue_size=1)
        rospy.Subscriber('range', Range, self.on_range, queue_size=1)
        rospy.Subscriber('imu', Imu, self.on_imu, queue_size=10)
        rospy.Subscriber('image', Image, self.on_image, queue_size=1, buff_size=2**24)
        rospy.Subscriber('navigation/command', NavigationCommand, self.on_command, queue_size=1)
        rospy.Subscriber('navigation/status', NavigationStatus, self.on_nav, queue_size=1)
        rospy.Service('~start', Trigger, self.start)
        rospy.Service('~abort', Trigger, self.abort_service)
        rospy.Service('~land_now', Trigger, self.land_service)
        rospy.on_shutdown(self.shutdown)
        self.image_timer = rospy.Timer(rospy.Duration(1.0 / self.visual['detection_rate_hz']),
                                       self.process_latest_image)
        self.timer = rospy.Timer(rospy.Duration(1.0 / self.visual['control_rate_hz']), self.tick)

    def on_pose(self, msg):
        try:
            position, yaw = pose_values(msg)
            now = rospy.Time.now()
            accepted = False
            if (msg.header.frame_id == self.cfg['frames']['map_frame']
                    and fresh(msg.header.stamp, now, self.validation['pose_timeout_s'])):
                with self.sensor_lock:
                    if self.pose is None or msg.header.stamp > self.pose.header.stamp:
                        self.pose = msg
                        accepted = True
            rospy.loginfo_throttle(.5,
                'Pose input: frame=%s stamp=%.3f age=%.3f s xyz=(%.3f, %.3f, %.3f) yaw=%+.3f rad accepted=%s',
                msg.header.frame_id, msg.header.stamp.to_sec(), (now - msg.header.stamp).to_sec(),
                position[0], position[1], position[2], yaw, accepted)
        except ValueError as exc:
            rospy.logwarn_throttle(1.0, 'Invalid pose input: %s', exc)

    def on_range(self, msg):
        if (math.isfinite(msg.range) and math.isfinite(msg.min_range) and math.isfinite(msg.max_range)
                and msg.min_range <= msg.range <= msg.max_range):
            with self.sensor_lock:
                self.range = msg

    def on_imu(self, msg):
        q = msg.orientation
        values = [q.x, q.y, q.z, q.w]
        if (msg.orientation_covariance[0] != -1 and np.all(np.isfinite(values))
                and abs(np.linalg.norm(values) - 1.0) < 0.05):
            with self.sensor_lock:
                self.imu = msg
                self.imu_history.append(msg)

    @staticmethod
    def attitude(msg):
        q = msg.orientation
        return euler_from_quaternion([q.x, q.y, q.z, q.w])

    def on_image(self, msg):
        # Never run expensive vision in the subscriber thread: keep draining
        # incoming images, replacing the one pending slot with the newest frame.
        with self.sensor_lock:
            if self.pending_image is None or msg.header.stamp > self.pending_image.header.stamp:
                self.pending_image = msg

    def process_latest_image(self, _):
        with self.sensor_lock:
            msg, self.pending_image = self.pending_image, None
        if msg is not None:
            self.process_image(msg)

    def process_image(self, msg):
        if not self.image_lock.acquire(False):
            return
        try:
            stamp = msg.header.stamp.to_sec()
            cutoff = getattr(self, 'ring_detection_after', None)
            if cutoff is not None and stamp <= cutoff:
                return
            if stamp <= self.last_image_processed:
                return
            if not fresh(msg.header.stamp, rospy.Time.now(), self.visual['image_timeout_s']):
                return
            if stamp - self.last_image_processed < 1.0 / self.visual['detection_rate_hz']:
                return
            self.last_image_processed = stamp
            processing_started = rospy.Time.now().to_sec()
            observation = None
            reason = ''
            image_valid = False
            try:
                bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
                if self.state == 'RING' and self.phase in ('takeoff_wait', 'height'):
                    # Keep the camera visible while rising, without acquiring a
                    # ground/background circle or updating the tracker.
                    debug = bgr
                    reason = 'Circle detection paused until search height is stable'
                else:
                    observation, debug = self.detector.detect(bgr, stamp)
                    if observation is None:
                        reason = self.detector.reason or 'No currently supported target outline'
                image_valid = True
                if self.debug_pub.get_num_connections():
                    output = self.bridge.cv2_to_imgmsg(debug, encoding='bgr8')
                    output.header = msg.header
                    self.debug_pub.publish(output)
            except (ValueError, cv2.error) as exc:
                reason = str(exc)
            completed_age = rospy.Time.now().to_sec() - stamp
            if observation is not None and not 0 <= completed_age <= self.visual['image_timeout_s']:
                observation = None
                reason = 'Processed image expired: age=%.3fs limit=%.3fs' % (
                    completed_age, self.visual['image_timeout_s'])
            with self.sensor_lock:
                self.observation, self.image_stamp, self.image_reason = (
                    observation, msg.header.stamp if image_valid else rospy.Time(0), reason)
            diagnostic = {k: v for k, v in (observation or {}).items() if k != 'ellipse'}
            diagnostic.update(detected=observation is not None, stamp=stamp, reason=reason)
            diagnostic.update(image_age_s=rospy.Time.now().to_sec() - stamp,
                              processing_s=rospy.Time.now().to_sec() - processing_started)
            self.feature_pub.publish(String(data=json.dumps(diagnostic)))
            rospy.loginfo_throttle(1.0, 'Vision: detected=%s age=%.3fs processing=%.3fs track=%s mode=%s reason=%s',
                                   observation is not None, diagnostic['image_age_s'],
                                   diagnostic['processing_s'], diagnostic.get('track_id'),
                                   diagnostic.get('tracking_mode', 'missing'), reason or 'ok')
        except Exception as exc:
            with self.sensor_lock:
                self.observation, self.image_reason = None, 'Image rejected: ' + str(exc)
            rospy.logwarn_throttle(2.0, 'Image rejected: %s', exc)
        finally:
            self.image_lock.release()

    def on_command(self, msg):
        values = [msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z, msg.twist.angular.z]
        if msg.header.frame_id == 'base_link' and np.all(np.isfinite(values)):
            with self.lock:
                self.command = msg

    def on_nav(self, msg):
        with self.lock:
            self.nav = msg

    def transition(self, state, phase, now):
        rospy.loginfo('Mission: %s/%s -> %s/%s', self.state, self.phase, state, phase)
        self.state, self.phase, self.phase_since = state, phase, now
        self.reason = ''

    def cancel_navigation(self):
        self.cancel_pub.publish(UInt64(data=self.route))
        self.nav_active = False
        self.command = None

    def fresh_range(self, now):
        return self.range is not None and fresh(self.range.header.stamp, now, self.validation['tof_timeout_s'])

    def fresh_imu(self, now):
        return self.imu is not None and fresh(self.imu.header.stamp, now, self.visual['imu_timeout_s'])

    def fresh_pose(self, now):
        return self.pose is not None and fresh(self.pose.header.stamp, now, self.validation['pose_timeout_s'])

    def make_planner(self, navigation):
        bounds = self.cfg['map']['bounds']
        planner = navigation['planner']
        return Planner([bounds[k] for k in ('x_min_m', 'x_max_m', 'y_min_m', 'y_max_m')],
                       self.cfg['map']['grid_resolution_m'],
                       [{'x': p['x_m'], 'y': p['y_m'], 'radius': p['radius_m'] + planner['radar_clearance_m']} for p in self.cfg['map']['obstacles']],
                       self.flight['vehicle_radius_m'] + self.flight['safety_clearance_m'],
                       algorithm=planner['algorithm'], python_robotics_root=planner['python_robotics_root'],
                       allow_diagonal_motion=planner['allow_diagonal_motion'])

    def validate_start(self, now):
        if not self.cfg.get('enable_flight', False):
            raise ValueError('Flight output disabled; start service cannot fly in preview mode')
        if self.state != 'IDLE' or self.flight_owned:
            raise ValueError('Mission already started; restart the program on the ground to reset')
        if not self.fresh_range(now):
            raise ValueError('Waiting for bottom ToF for fixed-height flight')
        if self.servo.use_yaw and not self.fresh_imu(now):
            raise ValueError('Initial-heading crossing requires a fresh IMU before takeoff')
        if not fresh(self.image_stamp, now, self.visual['image_timeout_s']):
            raise ValueError('Waiting for a current camera image')
        if min(pub.get_num_connections() for pub in (self.velocity_pub, self.takeoff_pub, self.land_pub)) == 0:
            raise ValueError('Driver must subscribe to cmd_vel, takeoff and land')
        self.limits = self.cfg['navigation']['controller']['command_limit']
        self.planner = self.make_planner(self.cfg['navigation'])

    def start(self, _):
        with self.lock:
            try:
                now = rospy.Time.now()
                with self.sensor_lock:
                    self.validate_start(now)
                    self.initial_yaw = self.attitude(self.imu)[2] if self.fresh_imu(now) else 0.0
                self.servo.reset()
                self.heading_search = HeadingSearch(self.visual)
                self.cancel_navigation()
                self.flight_owned = True
                self.seen_ring = False
                self.target_lock_count = 0
                self.target_lock_stamp = None
                self.target_track_id = None
                self.forward_since = self.motion_stamp = self.pose_acquire_since = None
                self.forward_time = self.blind_time = 0.0
                self.was_forward = self.was_blind = self.blind_allowed = False
                self.stable_poses, self.last_pose_stamp, self.previous_pose = 0, None, None
                self.last_seen = None
                self.height_since = None
                self.aligned_since = None
                self.height_samples = deque()
                self.last_height_stamp = None
                self.stage_since = now
                self.transition('RING', 'takeoff_wait', now)
                self.takeoff_pub.publish(Empty())
                return TriggerResponse(True, 'Takeoff requested; stage 1 uses image feedback without /pose')
            except (ValueError, KeyError, TypeError) as exc:
                return TriggerResponse(False, str(exc))

    def land(self, now, reason='Operator requested landing'):
        self.cancel_navigation()
        self.transition('LAND', 'descend', now)
        self.reason = reason
        self.landed_since = None
        self.velocity_pub.publish(Twist())
        self.land_pub.publish(Empty())

    def abort_service(self, _):
        with self.lock:
            if not self.flight_owned:
                return TriggerResponse(False, 'No flight is controlled by this mission')
            self.cancel_navigation()
            self.transition('ABORTED', 'hold', rospy.Time.now())
            self.velocity_pub.publish(Twist())
            return TriggerResponse(True, 'Autonomy stopped; zero velocity requested; land_now remains available')

    def land_service(self, _):
        with self.lock:
            if not self.flight_owned:
                return TriggerResponse(False, 'No flight is controlled by this mission')
            self.land(rospy.Time.now())
            return TriggerResponse(True, 'Landing requested at the current position')

    def target_height(self):
        if self.state == 'RING' and self.phase not in ('descend', 'traverse'):
            return self.flight.get('search_height_m', self.flight['fixed_height_m'])
        return self.flight['fixed_height_m']

    def height_command(self):
        """Example-style fixed vertical commands, followed by zero vertical RC."""
        if self.state != 'RING':
            return 0.0
        if self.phase == 'height':
            error = self.target_height() - self.range.range
            if error > self.takeoff['height_tolerance_m']:
                return self.takeoff['vertical_command_limit']
            if error < -self.takeoff['height_tolerance_m']:
                return -self.crossing['descent_command']
            return 0.0
        if self.phase == 'descend':
            if self.range.range > self.flight['fixed_height_m'] + self.crossing['height_tolerance_m']:
                return -self.crossing['descent_command']
        # Searching, alignment, committed crossing and pose-wait do not chase height.
        return 0.0

    def search_yaw_command(self, yaw):
        if self.servo.use_yaw:
            # Fixed-yaw mode must not spin away from the manually aligned ring.
            return self.servo.heading_command(rospy.Time.now().to_sec(), wrap(
                self.initial_yaw + self.servo.fixed_yaw - yaw))
        direction = -1.0 if self.visual['search_yaw_direction'] == 'cw' else 1.0
        return direction * self.visual['search_yaw_command']

    def heading_search_state(self):
        if not hasattr(self, 'heading_search'):
            self.heading_search = HeadingSearch(self.visual)
        return self.heading_search

    def ring_loss_reason(self, now):
        if not fresh(self.image_stamp, now, self.visual['image_timeout_s']):
            return 'Processed image unavailable/stale: ' + (self.image_reason or 'check camera timestamps and processing latency')
        if self.observation is not None:
            return 'Ring feature is stale: age=%.2f s' % (now.to_sec() - self.observation['stamp'])
        return self.image_reason or 'No accepted grayscale ring in the latest image'

    def ring_step(self, now):
        # Account for commands actually issued, not the time since a target was
        # last detected. Neither reacquisition nor commitment resets budgets.
        stamp = getattr(self, 'motion_stamp', None)
        dt = 0.0 if stamp is None else max(0.0, now.to_sec() - stamp)
        self.forward_time = getattr(self, 'forward_time', 0.0) + (dt if getattr(self, 'was_forward', False) else 0.0)
        self.blind_time = getattr(self, 'blind_time', 0.0) + (dt if getattr(self, 'was_blind', False) else 0.0)
        self.motion_stamp = now.to_sec()
        result = self._ring_step(now)
        self.was_forward = result is not None and result.linear.x > 0 and self.state == 'RING'
        self.was_blind = self.was_forward and getattr(self, 'using_blind', False)
        if self.was_forward and getattr(self, 'forward_since', None) is None:
            self.forward_since = now
        return result

    def control_observation(self, now, yaw):
        observation = self.observation
        if observation is None or not 0 <= now.to_sec() - observation['stamp'] <= self.visual['image_timeout_s']:
            return None
        observation = dict(observation)
        if 'capture_yaw' in observation:
            observation['capture_bearing'] = observation['bearing']
            observation['relative_capture_yaw'] = wrap(observation['capture_yaw'] - self.initial_yaw)
            observation['bearing'] = wrap(observation['bearing'] + observation['capture_yaw'] - yaw)
        return observation

    def update_carpet_pose(self, now):
        earliest = self.pose_acquire_since
        if (earliest is None or not self.fresh_pose(now)
                or self.pose.header.frame_id != self.cfg['frames']['map_frame']
                or self.pose.header.stamp <= earliest):
            self.stable_poses, self.previous_pose, self.last_pose_stamp = 0, None, None
            return False
        try:
            p, _ = pose_values(self.pose)
        except ValueError:
            self.stable_poses, self.previous_pose, self.last_pose_stamp = 0, None, None
            return False
        # Keep the diagnostic field compatible, but one valid new pose suffices.
        self.stable_poses = 1
        self.last_pose_stamp, self.previous_pose = self.pose.header.stamp, p
        return True

    def start_carpet_navigation(self, now):
        with self.sensor_lock:
            if not self.update_carpet_pose(now):
                return False
            # Receiving the new pose ends forward crossing even if planning
            # needs to wait. A map/route issue must not trigger landing here.
            self.via_index = 0
            self.carpet_goal_phase = 'to_start'
            self.route_retry_at = now
            self.stage_since = now
            self.transition('CARPET', 'plan', now)
            self.prepare_carpet_route(now)
            return True

    def prepare_carpet_route(self, now):
        """Keep the destination while waiting for a usable pose or route."""
        if now < getattr(self, 'route_retry_at', now):
            return
        target_phase = getattr(self, 'carpet_goal_phase', 'to_start')
        target = (self.carpet['via_points_xy_m'][getattr(self, 'via_index', 0)] if target_phase == 'to_via'
                  else self.carpet['goal_xy_m' if target_phase == 'to_goal' else 'start_xy_m'])
        p, _ = pose_values(self.pose)
        try:
            if self.in_radar(p[:2]):
                self.begin_radar_return(now)
                return
            if not self.planner.obstacle_clear(p[:2], p[:2]):
                self.cancel_navigation()
                self.transition('CARPET', 'recover_clearance', now)
                self.reason = 'Returning outside planning inflation; not inside judge radar zone'
                return
            if not self.planner.inside(p[:2], self.planner.resolution):
                self.entry_xy = self.planner.entry_point(p[:2])
                self.cancel_navigation()
                self.transition('CARPET', 'enter_map', now)
                rospy.loginfo('Carpet entry: pose=(%.3f, %.3f), entry=(%.3f, %.3f)',
                              p[0], p[1], self.entry_xy[0], self.entry_xy[1])
                return
            self.send_route(target, now)
            self.transition('CARPET', target_phase, now)
            self.reason = 'Following route to carpet ' + target_phase[3:]
            if target_phase == 'to_via':
                self.reason += ' %d/%d' % (getattr(self, 'via_index', 0) + 1, len(self.carpet['via_points_xy_m']))
        except ValueError as exc:
            # Retry at the existing command timeout interval, not every 20 Hz tick.
            self.route_retry_at = now + rospy.Duration(self.validation['navigation_timeout_s'])
            self.transition('CARPET', 'plan', now)
            self.reason = 'Waiting to plan carpet route: ' + str(exc)
            rospy.logwarn_throttle(1.0, self.reason)

    def crossing_velocity(self, now, yaw):
        # Resolve the committed heading into the current body frame. Holding
        # yaw alone leaves the forward velocity rotating with the aircraft.
        error = wrap(self.commit_yaw - yaw) if self.fresh_imu(now) else 0.0
        speed = self.crossing['forward_command']
        return speed * math.cos(error), speed * math.sin(error)

    def _ring_step(self, now):
        """Manual workflow: reach height, center horizontally, then fly through."""
        result = Twist()
        self.using_blind = False
        elapsed = (now - self.phase_since).to_sec()
        if self.phase == 'takeoff_wait':
            if elapsed >= self.flight['takeoff_wait_s']:
                self.transition('RING', 'height', now)
            return None
        if not self.fresh_range(now):
            if self.servo.use_yaw:
                self.heading_search_state().pause()
            self.reason = 'Waiting for bottom ToF; holding position'
            return result
        if self.servo.use_yaw and not self.fresh_imu(now):
            self.heading_search_state().pause()
            self.reason = 'Waiting for IMU to hold initial heading'
            return result
        # Use ToF to reach the search/crossing height. Once lowering is finished,
        # send zero vertical RC during the pass; do not climb back on ToF error.
        if self.phase != 'traverse':
            result.linear.z = self.height_command()
        yaw = self.attitude(self.imu)[2] if self.fresh_imu(now) else self.initial_yaw
        if self.phase == 'height':
            error = self.target_height() - self.range.range
            stamp = self.range.header.stamp
            if abs(error) > self.takeoff['height_tolerance_m']:
                self.height_samples.clear()
            elif self.last_height_stamp is None or stamp > self.last_height_stamp:
                self.height_samples.append((stamp.to_sec(), self.range.range))
                cutoff = stamp.to_sec() - self.takeoff['stable_time_s']
                while len(self.height_samples) > 1 and self.height_samples[1][0] <= cutoff:
                    self.height_samples.popleft()
            self.last_height_stamp = stamp
            samples = self.height_samples
            span = max((p[1] for p in samples), default=0) - min((p[1] for p in samples), default=0)
            duration = samples[-1][0] - samples[0][0] if samples else 0.0
            ready = (abs(error) <= self.takeoff['height_tolerance_m']
                     and duration >= self.takeoff['stable_time_s']
                     and span <= self.takeoff['stable_height_span_m'])
            self.reason = 'Height: target=%.2f m ToF=%.2f m error=%+.2f m span=%.2f m stable=%.2f s cmd=%+.3f' % (
                self.target_height(), self.range.range, error, span, duration, result.linear.z)
            rospy.loginfo_throttle(1.0, self.reason)
            if ready:
                # Serialize with image processing so an old detection cannot be
                # published after clearing the target at the height/search boundary.
                with self.image_lock:
                    self.detector.reset()
                    with self.sensor_lock:
                        self.observation = None
                        self.pending_image = None
                        self.ring_detection_after = now.to_sec()
                    self.transition('RING', 'search', now)
            return result
        if self.phase == 'descend':
            result.linear.z = min(0.0, result.linear.z)
            # Horizontal alignment is complete. Ignore all circle measurements
            # from here onward: lower in place, then keep the committed heading.
            if self.fresh_imu(now):
                result.angular.z = clip(self.visual['yaw_gain'] * wrap(self.commit_yaw - yaw),
                                        self.limits['angular_z'])
            self.reason = 'Lowering in place: target=%.2f m ToF=%.2f m' % (
                self.flight['fixed_height_m'], self.range.range)
            if self.range.range <= self.flight['fixed_height_m'] + self.crossing['height_tolerance_m']:
                with self.sensor_lock:
                    self.pose = None
                    self.pose_acquire_since = rospy.Time.now()
                    self.stable_poses, self.previous_pose, self.last_pose_stamp = 0, None, None
                    self.transition('RING', 'traverse', now)
                result.linear.z = 0.0
                result.linear.x, result.linear.y = self.crossing_velocity(now, yaw)
            return result
        if self.phase == 'traverse':
            if self.start_carpet_navigation(now):
                return result
            # The ring naturally leaves the field of view while passing through it.
            # Do not require another circle, track ID, roundness vote or blind budget.
            result.linear.x, result.linear.y = self.crossing_velocity(now, yaw)
            self.using_blind = True
            self.reason = 'Flying forward until a new carpet pose arrives'
            if self.fresh_imu(now):
                result.angular.z = clip(self.visual['yaw_gain'] * wrap(self.commit_yaw - yaw),
                                        self.limits['angular_z'])
            return result
        observation = self.control_observation(now, yaw)
        if observation is None:
            self.aligned_since = None
            self.phase = 'search'
            self.reason = self.ring_loss_reason(now)
            if self.servo.use_yaw and self.fresh_imu(now):
                reference = wrap(self.initial_yaw + self.servo.fixed_yaw)
                x, y, rotate = self.heading_search_state().command(now.to_sec(), yaw, reference)
                result.linear.x, result.linear.y = x, y
                if rotate:
                    direction = -1.0 if self.visual['search_yaw_direction'] == 'cw' else 1.0
                    result.angular.z = direction * self.visual['search_yaw_command']
                    self.reason = 'Rotating to find ring before initial-heading alignment'
                else:
                    result.angular.z = clip(self.visual['yaw_gain'] * wrap(reference - yaw),
                                            min(self.visual['max_yaw_command'], self.limits['angular_z']))
                    self.reason = 'Holding initial heading; sweeping left/right for ring'
            elif not self.servo.use_yaw:
                direction = -1.0 if self.visual['search_yaw_direction'] == 'cw' else 1.0
                result.angular.z = direction * self.visual['search_yaw_command']
            return result
        self.seen_ring, self.last_seen = True, rospy.Time.from_sec(observation['stamp'])
        self.phase = 'align'
        bearing = observation['bearing']
        if self.servo.use_yaw:
            self.heading_search_state().observe(bearing, yaw, self.initial_yaw + self.servo.fixed_yaw)
        # The observation is in the live body frame. In initial-yaw mode,
        # project its ray onto reference left/right, then rotate the requested
        # lateral velocity back to the body frame while yaw is being restored.
        heading_error = wrap(self.initial_yaw + self.servo.fixed_yaw - yaw)
        reference_bearing = wrap(bearing - heading_error)
        if self.servo.use_yaw:
            lateral = clip(self.visual['lateral_gain'] * math.sin(reference_bearing),
                           self.visual['max_lateral_command'])
            result.linear.x = -math.sin(heading_error) * lateral
            result.linear.y = math.cos(heading_error) * lateral
        else:
            result.linear.y = clip(self.visual['lateral_gain'] * math.tan(bearing),
                                   self.visual['max_lateral_command'])
        if self.servo.use_yaw and self.fresh_imu(now):
            result.angular.z = clip(self.visual['yaw_gain'] * heading_error,
                                    min(self.visual['max_yaw_command'], self.limits['angular_z']))
        aligned = abs(bearing) <= self.visual['bearing_tolerance_rad']
        if self.servo.use_yaw:
            aligned = aligned and self.fresh_imu(now) and abs(heading_error) <= self.visual['yaw_tolerance_rad']
        self.reason = 'Horizontal alignment: bearing=%+.1f deg' % math.degrees(bearing)
        if self.servo.use_yaw:
            self.reason += ', reference bearing=%+.1f deg, initial-heading error=%+.1f deg' % (
                math.degrees(reference_bearing), math.degrees(heading_error))
        if aligned:
            result.linear.x = result.linear.y = 0.0
            if getattr(self, 'aligned_since', None) is None:
                self.aligned_since = now
            if (now - self.aligned_since).to_sec() >= self.visual['alignment_settle_s']:
                self.commit_yaw = wrap(self.initial_yaw + self.servo.fixed_yaw) if self.servo.use_yaw else yaw
                rospy.loginfo('Ring aligned: bearing=%+.3f rad, yaw=%+.3f rad; lowering in place',
                              bearing, yaw)
                self.transition('RING', 'descend', now)
                result.linear.z = self.height_command()
        else:
            self.aligned_since = None
        rospy.loginfo_throttle(1.0, self.reason + ', body_xy=(%+.3f, %+.3f)' % (
            result.linear.x, result.linear.y))
        return result

    def send_route(self, target, now):
        position, yaw = pose_values(self.pose)
        self.cancel_navigation()
        self.velocity_pub.publish(Twist())
        points = self.planner.plan(position[:2], target)
        rospy.loginfo('Carpet route: destination=%s via_index=%d start=(%.3f, %.3f) target=(%.3f, %.3f) points=%s',
                      getattr(self, 'carpet_goal_phase', self.phase), getattr(self, 'via_index', 0), position[0], position[1],
                      target[0], target[1], points)
        self.route += 1
        path = Path()
        path.header.stamp, path.header.frame_id = now, self.cfg['frames']['map_frame']
        path.poses = [waypoint(x, y, self.flight['fixed_height_m'], yaw, path.header.frame_id, now)
                      for x, y in (points[1:] or [target])]
        self.route_sent, self.nav_active, self.command = now, True, None
        self.path_pub.publish(RoutePath(route_id=self.route, path=path))

    def in_radar(self, xy):
        # Match score.py exactly: strict horizontal distance, no body inflation.
        return any(np.linalg.norm(np.asarray(xy) - [o['x_m'], o['y_m']]) < o['radius_m']
                   for o in self.cfg['map']['obstacles'])

    def begin_radar_return(self, now):
        self.cancel_navigation()
        self.return_yaw = pose_values(self.pose)[1]
        self.return_arrival_stamp = self.return_last_stamp = None
        self.transition('CARPET', 'radar_return', now)
        self.reason = 'Entered judge radar zone; flying directly to landing goal'
        rospy.logwarn_throttle(1.0, self.reason)

    def horizontal_limit(self):
        if self.state == 'CARPET':
            return self.limits.get('navigation_linear_xy', self.limits['linear_xy'])
        return self.limits['linear_xy']

    def horizontal_command(self, target, yaw_target):
        p, yaw = pose_values(self.pose)
        controller = self.cfg['navigation']['controller']
        velocity = controller['proportional_gain']['horizontal'] * (np.asarray(target) - p[:2])
        velocity *= min(1.0, self.horizontal_limit() / max(np.linalg.norm(velocity), 1e-9))
        command = Twist()
        command.linear.x = float(math.cos(yaw) * velocity[0] + math.sin(yaw) * velocity[1])
        command.linear.y = float(-math.sin(yaw) * velocity[0] + math.cos(yaw) * velocity[1])
        command.angular.z = clip(controller['proportional_gain']['yaw'] * wrap(yaw_target - yaw),
                                 self.limits['angular_z'])
        return command

    def radar_return_step(self, now):
        p, _ = pose_values(self.pose)
        tolerance = self.cfg['navigation']['controller']['arrival_tolerance']
        if np.linalg.norm(p[:2] - self.carpet['goal_xy_m']) <= tolerance['horizontal_position_m']:
            stamp = self.pose.header.stamp
            if (self.return_last_stamp is not None and
                    (stamp - self.return_last_stamp).to_sec() > self.validation['pose_timeout_s']):
                self.return_arrival_stamp = None
            self.return_last_stamp = stamp
            self.return_arrival_stamp = self.return_arrival_stamp or stamp
            if (stamp - self.return_arrival_stamp).to_sec() >= tolerance['settle_time_s']:
                self.land(now, 'Radar fallback reached landing goal')
            return Twist()
        self.return_arrival_stamp = self.return_last_stamp = None
        return self.horizontal_command(self.carpet['goal_xy_m'], self.return_yaw)

    def recover_clearance_step(self, now):
        p, yaw = pose_values(self.pose)
        if self.planner.obstacle_clear(p[:2], p[:2]):
            self.route_retry_at = now
            self.transition('CARPET', 'plan', now)
            self.prepare_carpet_route(now)
            return Twist()
        # Only the planning inflation is relaxed for this short connection.
        # Candidate connections still stay outside every judge radar disk.
        obstacles = self.cfg['map']['obstacles']
        candidates = []
        for o in obstacles:
            center = np.array([o['x_m'], o['y_m']])
            radius = (o['radius_m'] + self.planner.safety_margin
                      + self.cfg['navigation']['planner']['radar_clearance_m'])
            if np.linalg.norm(p[:2] - center) > radius:
                continue
            bearing = math.atan2(p[1] - center[1], p[0] - center[0])
            for angle in bearing + np.linspace(-math.pi, math.pi, 33):
                q = center + (radius + self.planner.resolution) * np.array([math.cos(angle), math.sin(angle)])
                if self.planner.clear(q, q) and all(
                        point_segment_distance([other['x_m'], other['y_m']], p[:2], q) >= other['radius_m']
                        for other in obstacles):
                    candidates.append(q)
        if not candidates:
            self.reason = 'Waiting for a connection outside judge radar disks'
            return Twist()
        target = min(candidates, key=lambda q: np.linalg.norm(q - p[:2]))
        self.reason = 'Recovering planning clearance; judge radar zone not entered'
        return self.horizontal_command(target, yaw)

    def carpet_step(self, now):
        result = Twist()
        if not self.fresh_pose(now):
            self.return_arrival_stamp = self.return_last_stamp = None
            self.reason = 'Waiting for carpet pose; route retained'
            return result
        p, yaw = pose_values(self.pose)
        if self.phase != 'radar_return' and self.in_radar(p[:2]):
            self.begin_radar_return(now)
        if self.phase == 'radar_return':
            return self.radar_return_step(now)
        if self.phase == 'recover_clearance':
            return self.recover_clearance_step(now)
        if self.phase == 'plan':
            self.prepare_carpet_route(now)
            return result
        if not self.planner.obstacle_clear(p[:2], p[:2]):
            self.carpet_goal_phase = self.phase if self.phase in ('to_start', 'to_via', 'to_goal') else getattr(self, 'carpet_goal_phase', 'to_start')
            self.cancel_navigation()
            self.transition('CARPET', 'recover_clearance', now)
            return self.recover_clearance_step(now)
        if self.phase != 'enter_map' and not self.planner.inside(p[:2], self.planner.resolution):
            self.carpet_goal_phase = self.phase
            self.cancel_navigation()
            self.transition('CARPET', 'plan', now)
            self.prepare_carpet_route(now)
            return result
        if self.phase == 'enter_map':
            if self.planner.inside(p[:2], self.planner.resolution):
                self.prepare_carpet_route(now)
                return result
            if not self.planner.obstacle_clear(p[:2], self.entry_xy):
                self.transition('CARPET', 'plan', now)
                self.prepare_carpet_route(now)
                return result
            gain = self.cfg['navigation']['controller']['proportional_gain']['horizontal']
            velocity = gain * (np.asarray(self.entry_xy) - p[:2])
            speed = np.linalg.norm(velocity)
            if speed > self.horizontal_limit():
                velocity *= self.horizontal_limit() / speed
            result.linear.x = math.cos(yaw) * velocity[0] + math.sin(yaw) * velocity[1]
            result.linear.y = -math.sin(yaw) * velocity[0] + math.cos(yaw) * velocity[1]
            self.reason = 'Entering carpet: position=(%.2f, %.2f), entry=(%.2f, %.2f)' % (
                p[0], p[1], self.entry_xy[0], self.entry_xy[1])
            rospy.loginfo_throttle(1.0, self.reason)
            return result
        if (self.nav is None or not fresh(self.nav.header.stamp, now, self.validation['navigation_timeout_s'])
                or self.nav.route_id != self.route):
            self.reason = 'Waiting for navigation route acknowledgement; route retained'
            return result
        if self.nav.status in ('replan', 'rejected', 'path_deviation'):
            self.carpet_goal_phase = self.phase
            self.prepare_carpet_route(now)
            return result
        if self.nav.status in ('waiting_pose', 'pose_lost', 'idle'):
            self.reason = 'Waiting for navigation pose; route retained'
            return result
        if self.nav.status == 'reached':
            if self.phase in ('to_start', 'to_via'):
                if self.phase == 'to_start':
                    self.via_index = 0
                else:
                    self.via_index = getattr(self, 'via_index', 0) + 1
                self.carpet_goal_phase = ('to_via' if self.via_index < len(self.carpet['via_points_xy_m'])
                                          else 'to_goal')
                self.transition('CARPET', 'plan', now)
                self.prepare_carpet_route(now)
            else:
                self.cancel_navigation()
                if self.carpet['land_at_finish']:
                    self.land(now, 'Carpet goal reached; landing requested')
                else:
                    self.transition('COMPLETE', 'hold', now)
            return result
        if (self.nav.status not in ('active', 'recovering') or self.command is None
                or self.command.route_id != self.route
                or not fresh(self.command.header.stamp, now, self.validation['navigation_timeout_s'])):
            self.reason = 'Waiting for current navigation command; route retained'
            return result
        return copy.deepcopy(self.command.twist)

    def publish_command(self, now, command):
        preview = TwistStamped()
        preview.header.stamp, preview.header.frame_id = now, 'base_link'
        preview.twist = command or Twist()
        self.preview_pub.publish(preview)
        if self.flight_owned and self.velocity_pub and command is not None:
            # Keep internal body-frame commands and forward-time accounting unchanged.
            driver_command = Twist()
            driver_command.linear.x = command.linear.x * self.flight['driver_forward_sign']
            driver_command.linear.y = command.linear.y
            driver_command.linear.z = command.linear.z
            driver_command.angular.x = command.angular.x
            driver_command.angular.y = command.angular.y
            driver_command.angular.z = command.angular.z
            self.velocity_pub.publish(driver_command)
            if self.state == 'RING' and self.phase in ('descend', 'traverse'):
                yaw = self.attitude(self.imu)[2] if self.fresh_imu(now) else float('nan')
                reference = getattr(self, 'commit_yaw', float('nan'))
                rospy.loginfo_throttle(1.0,
                    'Crossing: phase=%s target=%.2f m ToF=%.2f m '
                    'driver_x=%+.3f driver_y=%+.3f driver_z=%+.3f '
                    'reference_yaw=%+.3f yaw=%+.3f yaw_error=%+.3f yaw_command=%+.3f',
                    self.phase, self.flight['fixed_height_m'],
                    self.range.range if self.range is not None else float('nan'),
                    driver_command.linear.x, driver_command.linear.y, driver_command.linear.z,
                    reference, yaw, wrap(reference - yaw), driver_command.angular.z)
            elif self.state == 'CARPET':
                rospy.loginfo_throttle(1.0,
                    'Carpet command: phase=%s driver_xyz=(%+.3f, %+.3f, %+.3f) ToF=%.2f m',
                    self.phase, driver_command.linear.x, driver_command.linear.y, driver_command.linear.z,
                    self.range.range if self.range is not None else float('nan'))

    def tick(self, _):
        with self.lock:
            now = rospy.Time.now()
            command = Twist()
            try:
                if self.state == 'RING':
                    command = self.ring_step(now)
                elif self.state == 'CARPET':
                    command = self.carpet_step(now)
                elif self.state == 'LAND':
                    command = None
                    if self.fresh_range(now) and self.range.range <= self.flight['landed_tof_threshold_m']:
                        self.landed_since = self.landed_since or now
                        if (now - self.landed_since).to_sec() >= self.flight['landed_hold_s']:
                            self.flight_owned = False
                            self.transition('COMPLETE', 'ground_range_confirmed', now)
                    else:
                        self.landed_since = None
                    if self.state == 'LAND' and (now - self.phase_since).to_sec() > self.validation['state_timeout_s']['land']:
                        self.transition('ABORTED', 'hold', now)
                        self.reason = 'Landing confirmation timed out; check the aircraft and use manual control'
                if command is not None and self.flight_owned:
                    values = [command.linear.x, command.linear.y, command.linear.z, command.angular.z]
                    if not np.all(np.isfinite(values)):
                        raise ValueError('Non-finite flight command rejected')
                    norm = math.hypot(command.linear.x, command.linear.y)
                    factor = min(1.0, self.horizontal_limit() / max(norm, 1e-9))
                    command.linear.x *= factor
                    command.linear.y *= factor
                    z_limit = (self.takeoff['vertical_command_limit'] if self.state == 'RING' and self.phase == 'height'
                               else self.limits['linear_z'])
                    command.linear.z = clip(command.linear.z, z_limit)
                    command.angular.z = clip(command.angular.z, self.limits['angular_z'])
            except (ValueError, KeyError, TypeError) as exc:
                rospy.logerr('Mission stopped: %s', exc)
                if self.state == 'RING':
                    self.land(now, str(exc))
                    command = None
                else:
                    self.cancel_navigation()
                    self.transition('ABORTED', 'hold', now)
                    self.reason, command = str(exc), Twist()
            self.publish_command(now, command)
            self.status_pub.publish(String(data=json.dumps(dict(
                state=self.state, phase=self.phase, stage=('ring' if self.state == 'RING' else
                'carpet' if self.state == 'CARPET' else self.state.lower()),
                route=self.route, reason=self.reason, stamp=now.to_sec(), via_index=getattr(self, 'via_index', 0),
                use_yaw=self.servo.use_yaw, stable_pose_frames=self.stable_poses,
                vision_reason=self.image_reason, servo_phase=self.servo.phase,
                target_lock_frames=self.target_lock_count,
                target_track_id=self.target_track_id,
                forward_command_time_s=self.forward_time, blind_command_time_s=self.blind_time,
                blind_allowed=self.blind_allowed,
                target_height_m=self.target_height(),
                measured_height_m=None if self.range is None else self.range.range))))

    def shutdown(self):
        if self.flight_owned and self.velocity_pub:
            self.velocity_pub.publish(Twist())


if __name__ == '__main__':
    rospy.init_node('mission')
    CompetitionMission()
    rospy.spin()
