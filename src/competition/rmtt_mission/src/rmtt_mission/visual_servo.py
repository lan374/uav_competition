"""Planar image feedback for a fixed-height drone; no map position required."""
import math


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def clip(value, limit):
    return max(-limit, min(limit, value))


class VisualServo:
    def __init__(self, config, use_yaw=False, fixed_yaw_rad=0.0):
        if not isinstance(use_yaw, bool):
            raise ValueError('gate/use_yaw must be a boolean')
        if not math.isfinite(fixed_yaw_rad):
            raise ValueError('gate/fixed_yaw_rad must be finite')
        self.cfg = config
        self.use_yaw, self.fixed_yaw = use_yaw, fixed_yaw_rad
        for key in ('image_timeout_s', 'alignment_settle_s', 'bearing_tolerance_rad', 'yaw_tolerance_rad', 'yaw_gain', 'lateral_gain',
                    'max_yaw_command', 'max_lateral_command',
                    'probe_command', 'probe_duration_s', 'min_probe_duration_s',
                    'settle_s', 'max_probe_time_s', 'max_probe_duration_s'):
            if not math.isfinite(config[key]) or config[key] <= 0:
                raise ValueError('visual_servo/%s must be finite and positive' % key)
        if not 0 < config['roundness_threshold'] <= 1:
            raise ValueError('Roundness threshold must be in (0, 1]')
        if not 0 <= config['roundness_improvement'] < 1:
            raise ValueError('Invalid roundness improvement threshold')
        for key in ('sample_frames', 'aligned_frames'):
            if isinstance(config[key], bool) or not isinstance(config[key], int) or config[key] < 2:
                raise ValueError('visual_servo/%s must be an integer >= 2' % key)
        if config['probe_command'] > config['max_lateral_command']:
            raise ValueError('Probe command exceeds lateral limit')
        if not config['min_probe_duration_s'] <= config['probe_duration_s'] <= config['max_probe_duration_s']:
            raise ValueError('Probe duration must lie between its minimum and maximum')
        self.reset()

    def reset(self):
        self.phase = 'baseline'
        self.direction = 1.0
        self.probe_duration = self.cfg['probe_duration_s']
        self.probe_time = 0.0
        self.last_step = None
        self.was_probing = False
        self.samples = []
        self.baseline = None
        self.flat_samples = 0
        self.phase_since = None
        self.last_stamp = None
        self.last_observation = None
        self.aligned = 0
        self.alignment_since = None
        self.stopped_since = None
        self.bearing_rate = 0.0
        self.rate_sample = None
        self.yaw_integral = 0.0
        self.yaw_time = None

    def interrupt(self):
        # Do not compare measurements across target loss or an interrupted probe.
        self.phase = 'baseline'
        self.was_probing = False
        self.samples = []
        self.baseline = None
        self.phase_since = None
        self.aligned = 0
        self.alignment_since = None
        self.last_observation = None
        self.stopped_since = None
        self.rate_sample = None
        self.bearing_rate = 0.0

    def pause(self):
        """Hold through a short detection gap without erasing alignment votes."""
        self.was_probing = False
        self.last_step = None
        self.phase, self.samples, self.baseline = 'baseline', [], None
        self.phase_since = None
        self.alignment_since = None
        self.stopped_since = None
        self.rate_sample = None
        self.bearing_rate = 0.0

    def heading_command(self, now, error):
        """Bounded integral action removes persistent small heading residuals."""
        dt = 0.0 if self.yaw_time is None else max(0.0, min(0.2, now - self.yaw_time))
        self.yaw_time = now
        gain = self.cfg.get('yaw_integral_gain', 0.0)
        proportional = self.cfg['yaw_gain'] * error
        limit = self.cfg['max_yaw_command']
        if abs(proportional + self.yaw_integral) < limit or error * self.yaw_integral < 0:
            self.yaw_integral = clip(self.yaw_integral + gain * error * dt, limit / 3)
        return clip(proportional + self.yaw_integral, limit)

    def forward_scale(self, observation, relative_yaw):
        """Re-evaluate forward permission on every measurement; no range gate."""
        heading = wrap(self.fixed_yaw - relative_yaw) if self.use_yaw else observation['bearing']
        bearing = observation['bearing']
        # Brake early when lateral image motion is carrying the target away.
        predicted = bearing + self.cfg.get('lateral_damping', 0.0) * self.bearing_rate
        error = max(abs(bearing), abs(predicted))
        return max(0.0, min(1.0, 1.0 - error / self.cfg.get('approach_bearing_rad', 0.06),
                            1.0 - abs(heading) / self.cfg.get('approach_yaw_rad', 0.10)))

    def step(self, now, observation, relative_yaw):
        """Return forward, left, yaw commands and whether a crossing may start."""
        zero = (0.0, 0.0, 0.0, False)
        if self.last_step is not None and self.was_probing:
            self.probe_time += max(0.0, now - self.last_step)
        self.last_step = now
        self.was_probing = False
        if self.probe_time >= self.cfg['max_probe_time_s']:
            raise ValueError('Visual alignment probe budget exhausted')
        if observation is None or not 0 <= now - observation['stamp'] <= self.cfg['image_timeout_s']:
            self.interrupt()
            return zero
        required = ('stamp', 'bearing', 'roundness', 'diameter_px')
        if not all(math.isfinite(observation[k]) for k in required) or not math.isfinite(relative_yaw):
            self.interrupt()
            return zero
        if not 0 < observation['roundness'] <= 1 or observation['diameter_px'] <= 0:
            self.interrupt()
            return zero
        new_frame = self.last_stamp is None or observation['stamp'] > self.last_stamp
        if self.last_stamp is not None and observation['stamp'] < self.last_stamp:
            self.interrupt()
            return zero
        self.last_stamp = observation['stamp']
        if new_frame and self.last_observation is not None:
            old = self.last_observation
            if (abs(wrap(observation['bearing'] - old['bearing'])) > 0.25
                    or not 0.7 < observation['diameter_px'] / old['diameter_px'] < 1.4):
                self.interrupt()
                return zero
        if new_frame:
            # Use a yaw-independent target angle to avoid treating camera yaw
            # correction as lateral drift. Derivatives use capture timestamps.
            angle = observation.get('capture_bearing', observation['bearing']) + observation.get('relative_capture_yaw', relative_yaw)
            if self.rate_sample is not None:
                stamp, previous = self.rate_sample
                dt = observation['stamp'] - stamp
                if dt > 0:
                    self.bearing_rate = 0.5 * self.bearing_rate + 0.5 * clip(wrap(angle - previous) / dt, 0.5)
            self.rate_sample = (observation['stamp'], angle)
        self.last_observation = dict(observation)
        c = self.cfg
        bearing = observation['bearing']
        yaw_error = wrap(self.fixed_yaw - relative_yaw) if self.use_yaw else bearing
        yaw = self.heading_command(now, yaw_error)
        centered = abs(bearing) <= c['bearing_tolerance_rad']
        facing = (abs(yaw_error) <= c['yaw_tolerance_rad'] if self.use_yaw
                  else observation['roundness'] >= c['roundness_threshold'])
        good = centered and facing
        # A frame captured before the command stopped lateral movement cannot
        # establish that the aircraft subsequently settled.
        if good:
            if self.stopped_since is None:
                self.stopped_since = now
        else:
            self.stopped_since = None
        if not good:
            self.alignment_since = None
        if new_frame:
            eligible = good and observation['stamp'] >= self.stopped_since
            self.aligned = self.aligned + 1 if eligible else 0
            if eligible and self.alignment_since is None:
                self.alignment_since = observation['stamp']
        if self.use_yaw:
            lateral = (0.0 if centered else
                       clip(c['lateral_gain'] * math.tan(bearing) +
                            c.get('lateral_damping', 0.0) * self.bearing_rate, c['max_lateral_command']))
        else:
            lateral = 0.0
            if facing:
                self.phase, self.samples, self.phase_since = 'baseline', [], None
            elif not centered:
                # A probe naturally moves the target off centre. Preserve its
                # baseline so re-centering does not erase the comparison.
                if self.phase == 'probe':
                    self.phase, self.phase_since, self.samples = 'settle', now, []
            elif self.phase == 'probe':
                elapsed = now - self.phase_since
                if elapsed < self.probe_duration:
                    lateral = self.direction * c['probe_command']
                else:
                    self.phase, self.phase_since, self.samples = 'settle', now, []
            elif self.phase == 'settle':
                if now - self.phase_since >= c['settle_s']:
                    self.phase, self.samples = 'evaluate', []
            elif new_frame:
                self.samples.append(observation['roundness'])
                if len(self.samples) >= c['sample_frames']:
                    average = sum(self.samples) / len(self.samples)
                    if self.phase == 'evaluate':
                        improvement = average - self.baseline
                        if improvement < -c['roundness_improvement']:
                            self.direction *= -1
                            self.probe_duration = max(c['min_probe_duration_s'], self.probe_duration / 2)
                            self.flat_samples = 0
                        elif improvement <= c['roundness_improvement']:
                            # Tiny probes can hide the gradient under image noise.
                            # Do not reverse on noise; obtain a measurable baseline.
                            self.flat_samples += 1
                            if self.flat_samples >= 3:
                                self.probe_duration = min(c['max_probe_duration_s'], self.probe_duration * 1.5)
                                self.flat_samples = 0
                        else:
                            self.flat_samples = 0
                    self.baseline, self.samples = average, []
                    if self.probe_time >= c['max_probe_time_s']:
                        raise ValueError('Visual alignment probe budget exhausted')
                    self.phase, self.phase_since = 'probe', now
                    lateral = self.direction * c['probe_command']
        # The image provides angular alignment only. Once aligned, the mission
        # starts its bounded timed traverse immediately, at any apparent size.
        forward = 0.0
        ready = (good and self.aligned >= c['aligned_frames']
                 and self.alignment_since is not None
                 and observation['stamp'] - self.alignment_since >= c['alignment_settle_s'])
        self.was_probing = not self.use_yaw and lateral != 0.0
        return forward, lateral, yaw, ready


def validate_competition_settings(settings):
    """Validate angular feedback and bounded timed crossing settings."""
    def positive(group, keys):
        for key in keys:
            value = group[key]
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError('%s must be a finite positive number' % key)

    v, f, c, carpet = (settings[k] for k in ('visual_servo', 'flight', 'crossing', 'carpet_navigation'))
    positive(v, ('control_rate_hz', 'detection_rate_hz', 'image_imu_slop_s', 'imu_timeout_s',
                 'max_tilt_rad', 'height_gain', 'search_yaw_command',
                 'target_loss_timeout_s', 'detection_grace_s', 'stage_timeout_s'))
    if isinstance(v['target_lock_frames'], bool) or not isinstance(v['target_lock_frames'], int) or v['target_lock_frames'] < 2:
        raise ValueError('visual_servo/target_lock_frames must be an integer >= 2')
    if v['detection_rate_hz'] > v['control_rate_hz']:
        raise ValueError('Detection rate must not exceed control rate')
    # Search rotation and visual alignment have different command limits.
    if v['search_yaw_direction'] not in ('cw', 'ccw'):
        raise ValueError('visual_servo/search_yaw_direction must be cw or ccw')
    # Both still pass through the same final driver yaw limit.
    yaw_limit = settings['navigation']['controller']['command_limit']['angular_z']
    positive({'angular_z': yaw_limit}, ('angular_z',))
    if v['search_yaw_command'] > yaw_limit:
        raise ValueError('visual_servo/search_yaw_command=%.3f exceeds navigation/controller/command_limit/angular_z=%.3f'
                         % (v['search_yaw_command'], yaw_limit))
    positive(f, ('fixed_height_m', 'vehicle_radius_m', 'vehicle_half_height_m', 'safety_clearance_m',
                 'takeoff_wait_s', 'landed_tof_threshold_m', 'landed_hold_s'))
    positive(settings['takeoff'], ('height_tolerance_m', 'height_timeout_s', 'vertical_command_limit', 'height_gain', 'stable_time_s'))
    positive(settings['validation'], ('pose_timeout_s', 'tof_timeout_s', 'navigation_timeout_s'))
    positive(settings['validation']['state_timeout_s'], ('land',))
    positive(carpet, ('max_pose_jump_m', 'localization_timeout_s', 'stage_timeout_s'))
    count = carpet['localization_frames']
    if isinstance(count, bool) or not isinstance(count, int) or count < 2:
        raise ValueError('carpet_navigation/localization_frames must be an integer >= 2')
    for key in ('start_xy_m', 'goal_xy_m'):
        values = carpet[key]
        if len(values) != 2 or not all(isinstance(x, (int, float)) and math.isfinite(x) for x in values):
            raise ValueError('carpet_navigation/%s must contain two finite coordinates' % key)
    if not isinstance(carpet['land_at_finish'], bool):
        raise ValueError('land_at_finish must be a boolean')
    positive(c, ('max_duration_s', 'duration_s', 'forward_command', 'max_blind_duration_s'))
    positive(v, ('approach_bearing_rad', 'approach_yaw_rad'))
    for key in ('lateral_damping', 'yaw_integral_gain'):
        if not math.isfinite(v[key]) or v[key] < 0:
            raise ValueError('visual_servo/%s must be finite and nonnegative' % key)
    if c['duration_s'] > c['max_duration_s']:
        raise ValueError('Crossing duration exceeds its configured maximum')
    if v['detection_grace_s'] >= v['target_loss_timeout_s']:
        raise ValueError('Detection grace must be shorter than target loss timeout')
    # Physical dimensions still check the vehicle fits, without estimating range.
    envelope = math.hypot(f['vehicle_radius_m'], f['vehicle_half_height_m']
                          + settings['takeoff']['height_tolerance_m']) + f['safety_clearance_m']
    if envelope >= settings['gate']['inner_radius_m']:
        raise ValueError('Vehicle envelope leaves insufficient gate clearance')
