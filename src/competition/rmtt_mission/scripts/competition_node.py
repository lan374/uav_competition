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
from rmtt_mission.visual_servo import VisualServo, clip, wrap, validate_competition_settings
from rmtt_perception.image_ring import RingImageDetector
from rmtt_navigation.geometry import fresh, pose_values, waypoint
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
        self.pending_image = None
        self.target_lock_count = 0
        self.target_lock_stamp = None
        self.target_track_id = None
        self.forward_since = None
        self.forward_time = self.blind_time = 0.0
        self.motion_stamp = None
        self.was_forward = self.was_blind = self.blind_allowed = False
        self.pose_acquire_since = None
        self.image_reason = 'Waiting for a camera image and IMU attitude'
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
            pose_values(msg)
            if (msg.header.frame_id == self.cfg['frames']['map_frame']
                    and fresh(msg.header.stamp, rospy.Time.now(), self.validation['pose_timeout_s'])):
                with self.sensor_lock:
                    if self.pose is None or msg.header.stamp > self.pose.header.stamp:
                        self.pose = msg
        except ValueError:
            pass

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
                with self.sensor_lock:
                    history = list(self.imu_history)
                if not history:
                    raise ValueError('No valid IMU orientation for image leveling')
                imu = min(history, key=lambda m: abs(m.header.stamp.to_sec() - stamp))
                if abs(imu.header.stamp.to_sec() - stamp) > self.visual['image_imu_slop_s']:
                    raise ValueError('Image and IMU timestamps differ too much')
                roll, pitch, yaw = self.attitude(imu)
                if max(abs(roll), abs(pitch)) > self.visual['max_tilt_rad']:
                    raise ValueError('Vehicle tilt exceeds the visual alignment limit')
                q = imu.orientation
                world_from_body = quaternion_matrix([q.x, q.y, q.z, q.w])[:3, :3]
                c, s = math.cos(yaw), math.sin(yaw)
                level_from_body = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]) @ world_from_body
                observation, debug = self.detector.detect(
                    self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8'), stamp, level_from_body)
                if observation is not None:
                    observation['capture_yaw'] = yaw
                image_valid = True
                if observation is None:
                    reason = self.detector.reason or 'No currently supported target outline'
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
                       [{'x': p['x_m'], 'y': p['y_m'], 'radius': p['radius_m']} for p in self.cfg['map']['obstacles']],
                       self.flight['vehicle_radius_m'] + self.flight['safety_clearance_m'],
                       algorithm=planner['algorithm'], python_robotics_root=planner['python_robotics_root'],
                       allow_diagonal_motion=planner['allow_diagonal_motion'])

    def validate_start(self, now):
        if not self.cfg.get('enable_flight', False):
            raise ValueError('Flight output disabled; start service cannot fly in preview mode')
        if self.state != 'IDLE' or self.flight_owned:
            raise ValueError('Mission already started; restart the program on the ground to reset')
        if self.cfg['system']['site_configured'] is not True:
            raise ValueError('Complete site measurements and set system/site_configured=true')
        if not self.fresh_range(now) or self.range.range > self.flight['landed_tof_threshold_m']:
            raise ValueError('A fresh ground-level bottom ToF reading is required')
        if not self.fresh_imu(now):
            raise ValueError('A fresh valid IMU orientation is required; /pose is not required')
        if not fresh(self.image_stamp, now, self.visual['image_timeout_s']):
            raise ValueError('No fresh processed camera image; check calibration, IMU timestamps and resolution')
        if self.nav is None or not fresh(self.nav.header.stamp, now, self.validation['navigation_timeout_s']):
            raise ValueError('No fresh navigation heartbeat')
        if min(pub.get_num_connections() for pub in (self.velocity_pub, self.takeoff_pub, self.land_pub)) == 0:
            raise ValueError('Driver must subscribe to cmd_vel, takeoff and land')
        duration, command = (self.crossing[k] for k in ('duration_s', 'forward_command'))
        if not all(math.isfinite(v) and v > 0 for v in (duration, command)):
            raise ValueError('Crossing command and duration must be positive')
        if duration > self.crossing['max_duration_s']:
            raise ValueError('Crossing duration exceeds its configured maximum')
        navigation = self.cfg['navigation']
        if navigation['frames']['map_frame'] != self.cfg['frames']['map_frame']:
            raise ValueError('Mission and navigation map frames differ')
        self.limits = navigation['controller']['command_limit']
        if max(command, self.visual['max_lateral_command']) > self.limits['linear_xy']:
            raise ValueError('Visual/crossing commands exceed navigation command limits')
        if self.visual['max_yaw_command'] > self.limits['angular_z']:
            raise ValueError('Visual yaw command exceeds navigation limit')
        if navigation['safety']['max_path_deviation_m'] >= self.flight['safety_clearance_m']:
            raise ValueError('Safety clearance must exceed maximum navigation path deviation')
        self.planner = self.make_planner(navigation)
        self.planner.plan(self.carpet['start_xy_m'], self.carpet['goal_xy_m'])

    def start(self, _):
        with self.lock:
            try:
                now = rospy.Time.now()
                with self.sensor_lock:
                    self.validate_start(now)
                    self.initial_yaw = self.attitude(self.imu)[2]
                self.servo.reset()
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
                self.height_samples = deque(maxlen=3)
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

    def height_command(self):
        climbing = self.state == 'RING' and self.phase == 'height'
        gain = self.takeoff['height_gain'] if climbing else self.visual['height_gain']
        limit = self.takeoff['vertical_command_limit'] if climbing else self.limits['linear_z']
        return clip(gain * (self.flight['fixed_height_m'] - self.range.range), limit)

    def search_yaw_command(self, yaw):
        if self.servo.use_yaw:
            # Fixed-yaw mode must not spin away from the manually aligned ring.
            return self.servo.heading_command(rospy.Time.now().to_sec(), wrap(
                self.initial_yaw + self.servo.fixed_yaw - yaw))
        direction = -1.0 if self.visual['search_yaw_direction'] == 'cw' else 1.0
        return direction * self.visual['search_yaw_command']

    def ring_loss_reason(self, now):
        if not fresh(self.image_stamp, now, self.visual['image_timeout_s']):
            return 'Processed image unavailable/stale: ' + (self.image_reason or 'check camera/IMU timestamps and processing latency')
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

    def finish_forward(self, now):
        # A protective stop is not a successful localization handoff.
        self.transition('CARPET', 'acquire_pose', now)
        self.stage_since = now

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
        # Keep the accepted pose unchanged while validating and planning a route.
        with self.sensor_lock:
            if not self.update_carpet_pose(now):
                return False
            p, _ = pose_values(self.pose)
            if not self.planner.clear(p[:2], p[:2]):
                raise ValueError('Carpet entry position conflicts with map bounds or radar exclusion zones')
            self.send_route(self.carpet['start_xy_m'], now)
            if self.state == 'RING':
                self.stage_since = now
            self.transition('CARPET', 'to_start', now)
            return True

    def _ring_step(self, now):
        result = Twist()
        self.using_blind = False
        elapsed = (now - self.phase_since).to_sec()
        if (now - self.stage_since).to_sec() > self.visual['stage_timeout_s']:
            raise ValueError('Ring crossing stage timed out')
        if self.phase == 'takeoff_wait':
            # Let the driver perform its takeoff without competing velocity commands.
            if elapsed >= self.flight['takeoff_wait_s']:
                self.transition('RING', 'height', now)
            return None
        if not self.fresh_range(now):
            age = (float('inf') if self.range is None else (now - self.range.header.stamp).to_sec())
            raise ValueError('Bottom ToF expired during fixed-height visual flight: age=%.3fs limit=%.3fs'
                             % (age, self.validation['tof_timeout_s']))
        if not self.fresh_imu(now):
            raise ValueError('IMU orientation expired during visual flight')
        roll, pitch, yaw = self.attitude(self.imu)
        if max(abs(roll), abs(pitch)) > self.visual['max_tilt_rad']:
            self.servo.interrupt()
            if self.phase == 'traverse':
                raise ValueError('Excessive vehicle tilt during committed crossing')
            return result
        result.linear.z = self.height_command()
        if self.phase == 'traverse' and self.start_carpet_navigation(now):
            return result
        forward_since = getattr(self, 'forward_since', None)
        if forward_since is not None:
            if (self.forward_time >= self.crossing['duration_s'] or
                    (now - forward_since).to_sec() >= self.crossing['max_duration_s']):
                self.finish_forward(now)
                self.reason = 'Forward time budget exhausted; motion stopped awaiting post-traverse pose'
                return result
        if self.phase == 'height':
            if elapsed > self.takeoff['height_timeout_s']:
                raise ValueError('Height acquisition timed out: target=%.2f m, ToF=%.2f m, tolerance=%.2f m' % (
                    self.flight['fixed_height_m'], self.range.range, self.takeoff['height_tolerance_m']))
            if self.last_height_stamp != self.range.header.stamp:
                self.height_samples.append(self.range.range)
                self.last_height_stamp = self.range.header.stamp
            height = float(np.median(self.height_samples))
            error = self.flight['fixed_height_m'] - height
            rospy.loginfo_throttle(1.0, 'Height: target=%.2f m, ToF=%.2f m, filtered=%.2f m, error=%+.2f m, command=%+.3f',
                                   self.flight['fixed_height_m'], self.range.range, height, error, result.linear.z)
            if (len(self.height_samples) >= 2 and abs(error) <= self.takeoff['height_tolerance_m']
                    and abs(self.range.range - self.flight['fixed_height_m']) <= self.takeoff['height_tolerance_m']):
                self.height_since = self.height_since or now
                if (now - self.height_since).to_sec() >= self.takeoff['stable_time_s']:
                    self.transition('RING', 'search', now)
                    rospy.loginfo('Height acquired; starting image search immediately')
                    if fresh(self.image_stamp, now, self.visual['image_timeout_s']):
                        result.angular.z = self.search_yaw_command(yaw)
            else:
                self.height_since = None
            return result
        if self.phase == 'traverse':
            observation = self.control_observation(now, yaw)
            result.angular.z = self.servo.heading_command(now.to_sec(), wrap(self.commit_yaw - yaw))
            if observation is not None:
                track_id = observation.get('track_id')
                if track_id is not None and track_id != getattr(self, 'target_track_id', None):
                    # A newly acquired target cannot inherit a crossing permit.
                    self.blind_allowed = False
                    self.finish_forward(now)
                    self.reason = 'Target identity changed during crossing; waiting for carpet pose'
                    return result
                _, lateral, _, ready = self.servo.step(now.to_sec(), observation, wrap(yaw - self.initial_yaw))
                scale = (self.servo.forward_scale(observation, wrap(yaw - self.initial_yaw))
                         if self.servo.last_observation is not None else 0.0)
                result.linear.x, result.linear.y = self.crossing['forward_command'] * scale, lateral
                self.blind_allowed = ready
                self.last_seen = rospy.Time.from_sec(observation['stamp'])
            elif getattr(self, 'blind_allowed', False) and self.blind_time < self.crossing['max_blind_duration_s']:
                heading_scale = max(0.0, 1.0 - abs(wrap(self.commit_yaw - yaw)) / self.visual['approach_yaw_rad'])
                result.linear.x = self.crossing['forward_command'] * heading_scale
                self.using_blind = True
            else:
                self.servo.pause()
                gap = float('inf') if self.last_seen is None else (now - self.last_seen).to_sec()
                if self.blind_time >= self.crossing['max_blind_duration_s'] or gap > self.visual['target_loss_timeout_s']:
                    self.finish_forward(now)
                    self.reason = 'Visual crossing feedback unavailable; forward motion stopped'
                else:
                    self.reason = 'Crossing correction interrupted; holding for the same target'
            return result
        observation = self.control_observation(now, yaw)
        if observation is None:
            # Missing detections stop translation immediately. Brief gaps retain
            # evidence; never advance or commit using a missing/stale image.
            gap = (float('inf') if self.target_lock_stamp is None
                   else now.to_sec() - self.target_lock_stamp)
            if gap > self.visual['detection_grace_s']:
                self.servo.interrupt()
                self.target_lock_count, self.target_lock_stamp = 0, None
            else:
                self.servo.pause()
            loss_reason = self.ring_loss_reason(now)
            if self.seen_ring:
                self.phase = 'reacquire_ring'
                self.reason = 'Ring temporarily lost: ' + loss_reason
                rospy.logwarn_throttle(1.0, self.reason)
                if (now - self.last_seen).to_sec() > self.visual['target_loss_timeout_s']:
                    raise ValueError('Ring lost before crossing commitment: ' + loss_reason)
            rospy.loginfo_throttle(1.0, 'Ring detection gap: %.2fs; confirmed=%d; %s',
                                   gap, self.target_lock_count, loss_reason)
            if not self.seen_ring:
                self.phase = 'search'
                self.reason = 'Looking for ring: ' + loss_reason
            if self.servo.use_yaw:
                result.angular.z = self.search_yaw_command(yaw)
            elif not self.seen_ring and fresh(self.image_stamp, now, self.visual['image_timeout_s']):
                result.angular.z = self.search_yaw_command(yaw)
            return result
        stamp = observation['stamp']
        track_id = observation.get('track_id')
        if track_id is not None and track_id != getattr(self, 'target_track_id', None):
            self.target_track_id = track_id
            self.target_lock_count, self.target_lock_stamp = 0, None
            self.servo.interrupt()
        if self.target_lock_stamp is None or stamp > self.target_lock_stamp:
            if self.target_lock_stamp is not None and stamp - self.target_lock_stamp > self.visual['detection_grace_s']:
                self.target_lock_count = 0
                self.servo.interrupt()
            self.target_lock_count += 1
            self.target_lock_stamp = stamp
        if self.target_lock_count < self.visual['target_lock_frames']:
            self.phase = 'confirm_ring'
            self.reason = 'Confirming ring: %d/%d unique image frames' % (
                self.target_lock_count, self.visual['target_lock_frames'])
            # Hold horizontal position while validating a candidate; a transient
            # background ellipse must not immediately trigger lateral movement.
            if self.servo.use_yaw:
                result.angular.z = self.search_yaw_command(yaw)
            return result
        self.seen_ring = True
        self.last_seen = rospy.Time.from_sec(stamp)
        self.reason = ''
        x, y, yaw_cmd, ready = self.servo.step(now.to_sec(), observation, wrap(yaw - self.initial_yaw))
        self.phase = 'align_fixed_yaw' if self.servo.use_yaw else 'align_roundness'
        heading_error = (wrap(self.servo.fixed_yaw - wrap(yaw - self.initial_yaw))
                         if self.servo.use_yaw else observation['bearing'])
        self.reason = ('Planar alignment: bearing=%+.1f deg, yaw_error=%+.1f deg, q=%.3f, aligned=%d/%d'
                       % (math.degrees(observation['bearing']), math.degrees(heading_error),
                          observation['roundness'], self.servo.aligned, self.visual['aligned_frames']))
        rospy.loginfo_throttle(1.0, self.reason)
        result.linear.x, result.linear.y, result.angular.z = x, y, yaw_cmd
        if self.servo.use_yaw and self.servo.last_observation is not None:
            # Approach under continuous feedback before the tighter blind-pass
            # permit. A lost measurement here stops translation immediately.
            result.linear.x = 0.5 * self.crossing['forward_command'] * self.servo.forward_scale(
                observation, wrap(yaw - self.initial_yaw))
        if ready:
            self.reason = ''
            self.commit_yaw = (wrap(self.initial_yaw + self.servo.fixed_yaw) if self.servo.use_yaw else yaw)
            with self.sensor_lock:
                # Discard pre-traverse cached poses, including a future-dated
                # cache. Only subsequently received, newer captures may hand off.
                self.pose = None
                self.pose_acquire_since = rospy.Time.now()
                self.stable_poses, self.previous_pose, self.last_pose_stamp = 0, None, None
                self.transition('RING', 'traverse', now)
            self.blind_allowed = True
            # Keep the approach budget when escalating to the crossing command.
            result.linear.x = self.crossing['forward_command'] * self.servo.forward_scale(
                observation, wrap(yaw - self.initial_yaw))
            result.linear.y = 0.0
            result.angular.z = self.servo.heading_command(now.to_sec(), wrap(self.commit_yaw - yaw))
        return result

    def send_route(self, target, now):
        position, yaw = pose_values(self.pose)
        self.cancel_navigation()
        self.velocity_pub.publish(Twist())
        points = self.planner.plan(position[:2], target)
        self.route += 1
        path = Path()
        path.header.stamp, path.header.frame_id = now, self.cfg['frames']['map_frame']
        path.poses = [waypoint(x, y, self.flight['fixed_height_m'], yaw, path.header.frame_id, now)
                      for x, y in (points[1:] or [target])]
        self.route_sent, self.nav_active, self.command = now, True, None
        self.path_pub.publish(RoutePath(route_id=self.route, path=path))

    def carpet_step(self, now):
        result = Twist()
        if (now - self.stage_since).to_sec() > self.carpet['stage_timeout_s']:
            raise ValueError('Carpet navigation stage timed out')
        if self.phase == 'acquire_pose':
            if self.fresh_range(now):
                result.linear.z = self.height_command()
            if (now - self.phase_since).to_sec() > self.carpet['localization_timeout_s']:
                raise ValueError('No fresh carpet localization after crossing')
            self.start_carpet_navigation(now)
            return result
        if not self.fresh_pose(now):
            raise ValueError('Carpet pose expired; navigation stopped')
        p, _ = pose_values(self.pose)
        if not self.planner.clear(p[:2], p[:2]):
            raise ValueError('Measured carpet position violates a map or radar exclusion boundary')
        if (self.nav is None or not fresh(self.nav.header.stamp, now, self.validation['navigation_timeout_s'])):
            raise ValueError('Navigation heartbeat expired')
        if (now - self.route_sent).to_sec() <= self.validation['navigation_timeout_s'] and (
                self.nav.route_id != self.route or self.command is None or self.command.route_id != self.route):
            return result
        if self.nav.route_id == self.route and self.nav.status == 'replan':
            self.send_route(self.carpet['start_xy_m'] if self.phase == 'to_start' else self.carpet['goal_xy_m'], now)
            self.reason = 'Replanning from the current safe carpet position'
            return result
        if self.nav.route_id != self.route or self.nav.status not in ('active', 'recovering', 'reached'):
            raise ValueError('Navigation failed or route not acknowledged: ' + self.nav.status)
        if (self.command is None or self.command.route_id != self.route
                or not fresh(self.command.header.stamp, now, self.validation['navigation_timeout_s'])):
            raise ValueError('Navigation command stream expired')
        if self.nav.status == 'reached':
            if self.phase == 'to_start':
                self.send_route(self.carpet['goal_xy_m'], now)
                self.transition('CARPET', 'to_goal', now)
            else:
                self.cancel_navigation()
                if self.carpet['land_at_finish']:
                    self.land(now, 'Carpet goal reached; landing requested')
                else:
                    self.transition('COMPLETE', 'hold', now)
            return result
        return copy.deepcopy(self.command.twist)

    def publish_command(self, now, command):
        preview = TwistStamped()
        preview.header.stamp, preview.header.frame_id = now, 'base_link'
        preview.twist = command or Twist()
        self.preview_pub.publish(preview)
        if self.flight_owned and self.velocity_pub and command is not None:
            self.velocity_pub.publish(command)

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
                    factor = min(1.0, self.limits['linear_xy'] / max(norm, 1e-9))
                    command.linear.x *= factor
                    command.linear.y *= factor
                    z_limit = (self.takeoff['vertical_command_limit'] if self.state == 'RING' and self.phase == 'height'
                               else self.limits['linear_z'])
                    command.linear.z = clip(command.linear.z, z_limit)
                    command.angular.z = clip(command.angular.z, self.limits['angular_z'])
            except (ValueError, KeyError, TypeError) as exc:
                rospy.logerr('Mission stopped: %s', exc)
                if self.state == 'RING' or (self.state == 'CARPET' and self.phase == 'acquire_pose'):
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
                route=self.route, reason=self.reason, stamp=now.to_sec(),
                use_yaw=self.servo.use_yaw, stable_pose_frames=self.stable_poses,
                vision_reason=self.image_reason, servo_phase=self.servo.phase,
                target_lock_frames=self.target_lock_count,
                target_track_id=self.target_track_id,
                forward_command_time_s=self.forward_time, blind_command_time_s=self.blind_time,
                blind_allowed=self.blind_allowed,
                target_height_m=self.flight['fixed_height_m'],
                measured_height_m=None if self.range is None else self.range.range))))

    def shutdown(self):
        if self.flight_owned and self.velocity_pub:
            self.velocity_pub.publish(Twist())


if __name__ == '__main__':
    rospy.init_node('mission')
    CompetitionMission()
    rospy.spin()
