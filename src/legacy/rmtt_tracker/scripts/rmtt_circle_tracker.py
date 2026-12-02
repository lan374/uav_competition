#!/usr/bin/env python3
"""Track a ring with its bottom-mounted nwpu QR and forward-facing camera."""

import math
import os
import threading
import time

import cv2
import rospy
import numpy as np
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Twist
from sensor_msgs.msg import CameraInfo, Image, RegionOfInterest


def find_circle(image, min_radius, max_radius, threshold, qr_center=None):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    gray = cv2.medianBlur(gray, 5)
    circles = cv2.HoughCircles(
        gray, cv2.HOUGH_GRADIENT, dp=1, minDist=70,
        param1=100, param2=threshold,
        minRadius=min_radius, maxRadius=max_radius)
    if circles is None:
        return None
    candidates = list(circles[0])
    if qr_center is not None:
        qx, qy = qr_center
        # The target QR is mounted at the bottom of the ring. Avoid selecting
        # an unrelated larger circle elsewhere in the image.
        candidates = [c for c in candidates if c[1] < qy
                      and abs(c[0] - qx) <= 1.25 * c[2]
                      and qy - c[1] <= 2.5 * c[2]]
        if not candidates:
            return None
        chosen = min(candidates, key=lambda c:
                     abs(c[0] - qx) / c[2] + abs((qy - c[1]) / c[2] - 1))
    else:
        chosen = max(candidates, key=lambda c: c[2])
    return tuple(float(value) for value in chosen)


def optical_to_body(vector, pitch_deg, yaw_deg):
    """Optical x-right/y-down/z-forward to body x-forward/y-left/z-up.

    Pitch is positive for a downward-mounted camera; yaw is positive leftward.
    Mount rotation is Rz(yaw) Ry(pitch), after the optical-axis conversion.
    """
    right, down, forward = vector
    pitch, yaw = math.radians(pitch_deg), math.radians(yaw_deg)
    x = math.cos(pitch) * forward - math.sin(pitch) * down
    y = -right
    z = -math.sin(pitch) * forward - math.cos(pitch) * down
    return (math.cos(yaw) * x - math.sin(yaw) * y,
            math.sin(yaw) * x + math.cos(yaw) * y, z)


def plane_yaw(quaternion, pitch_deg, yaw_deg):
    values = (quaternion.x, quaternion.y, quaternion.z, quaternion.w)
    norm = math.sqrt(sum(value * value for value in values))
    if not math.isfinite(norm) or norm < 1e-8:
        return None
    x, y, z, w = (value / norm for value in values)
    # A tag's local z axis is perpendicular to its printed plane.
    normal = (2 * (x * z + w * y), 2 * (y * z - w * x),
              1 - 2 * (x * x + y * y))
    return normal_yaw(normal, pitch_deg, yaw_deg)


def normal_yaw(normal, pitch_deg, yaw_deg):
    forward, left, up = optical_to_body(normal, pitch_deg, yaw_deg)
    if math.hypot(forward, left) < 0.1:
        return None  # A near-horizontal plane cannot define this yaw target.
    # Plane normals have two signs. Choose the forward-facing normal.
    if forward < 0:
        forward, left = -forward, -left
    return math.atan2(left, forward)



def qr_yaw_from_corners(corners, matrix, distortion, pitch_deg, yaw_deg,
                        min_side=24.0, max_error=2.5):
    """Only orientation is used; the square scale is deliberately non-metric."""
    points = np.asarray(corners, dtype=np.float64).reshape(4, 2)
    if not np.isfinite(points).all():
        return None
    if not cv2.isContourConvex(points.astype(np.float32).reshape(-1, 1, 2)):
        return None
    if min(np.linalg.norm(points - np.roll(points, -1, axis=0), axis=1)) < min_side:
        return None
    # IPPE square order; image corners follow the QR perimeter TL, TR, BR, BL.
    square = np.array([[-0.5, 0.5, 0], [0.5, 0.5, 0],
                       [0.5, -0.5, 0], [-0.5, -0.5, 0]], np.float64)
    candidates = []
    try:
        success, rvecs, tvecs, _ = cv2.solvePnPGeneric(
            square, points, matrix, distortion, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not success:
            return None
        for rvec, tvec in zip(rvecs, tvecs):
            if not np.isfinite(rvec).all() or not np.isfinite(tvec).all():
                continue
            rvec, tvec = cv2.solvePnPRefineLM(
                square, points, matrix, distortion, rvec, tvec)
            rotation, _ = cv2.Rodrigues(rvec)
            if min((rotation @ square.T + tvec.reshape(3, 1))[2]) <= 0:
                continue
            projection, _ = cv2.projectPoints(square, rvec, tvec, matrix, distortion)
            error = float(np.sqrt(np.mean(np.sum(
                (projection.reshape(4, 2) - points) ** 2, axis=1))))
            yaw = normal_yaw(rotation[:, 2], pitch_deg, yaw_deg)
            if yaw is not None and math.isfinite(error):
                candidates.append((error, yaw))
    except cv2.error:
        return None
    if not candidates:
        return None
    candidates.sort()
    error, yaw = candidates[0]
    if error > max_error:
        return None
    if len(candidates) > 1:
        other_error, other_yaw = candidates[1]
        difference = abs((yaw - other_yaw + math.pi / 2) % math.pi - math.pi / 2)
        if difference > math.radians(10) and other_error <= 1.5 * max(error, 0.1):
            return None  # Equally plausible but conflicting plane normals.
    return yaw, error


def detect_qr_pose(detector, image, info, text, pitch_deg, yaw_deg,
                   min_side, max_error):
    # Use original resolution to preserve detail in the bottom-mounted QR.
    found, contents, corners, _ = detector.detectAndDecodeMulti(image)
    if not found or corners is None:
        return None
    matches = [quad for value, quad in zip(contents, corners) if value == text]
    if len(matches) != 1:
        return None  # Reject wrong payload and duplicate matching targets.
    matrix = np.array(info.K, dtype=np.float64).reshape(3, 3)
    matrix[0, :] *= image.shape[1] / info.width
    matrix[1, :] *= image.shape[0] / info.height
    distortion = np.array(info.D, dtype=np.float64)
    result = qr_yaw_from_corners(matches[0], matrix,
        distortion if distortion.size else None, pitch_deg, yaw_deg,
        min_side, max_error)
    if result is None:
        return None
    return {'yaw': result[0], 'error': result[1], 'corners': matches[0]}

def circle_ray(circle, camera_info, width, height, pitch_deg, yaw_deg):
    x, y, _ = circle
    point = np.array([[[x * camera_info.width / width,
                        y * camera_info.height / height]]], dtype=np.float64)
    matrix = np.array(camera_info.K, dtype=np.float64).reshape(3, 3)
    distortion = np.array(camera_info.D, dtype=np.float64)
    point = cv2.undistortPoints(point, matrix,
                               distortion if distortion.size else None)[0, 0]
    return optical_to_body((point[0], point[1], 1.0), pitch_deg, yaw_deg)


def aim_pixel(info, width, height, pitch_deg, yaw_deg):
    pitch, yaw = math.radians(pitch_deg), math.radians(yaw_deg)
    # Body-forward direction, expressed back in optical coordinates.
    point = np.array([[[math.sin(yaw), -math.sin(pitch) * math.cos(yaw),
                        math.cos(pitch) * math.cos(yaw)]]], dtype=np.float64)
    matrix = np.array(info.K, dtype=np.float64).reshape(3, 3)
    distortion = np.array(info.D, dtype=np.float64)
    pixels, _ = cv2.projectPoints(point, np.zeros(3), np.zeros(3), matrix,
                                 distortion if distortion.size else None)
    x, y = pixels[0, 0]
    return x * width / info.width, y * height / info.height


def tracking_velocity(circle, ray, yaw_error, target_radius, gains, limits,
                      deadband, yaw_tolerance):
    command = Twist()
    if yaw_error is None:
        return command
    # Yaw follows the circle plane, not the line of sight to its center.
    errors = [0.0, 0.0, 0.0, yaw_error]
    if circle is not None and ray is not None and ray[0] > 0.1:
        errors[:3] = [(target_radius - circle[2]) / target_radius,
                      ray[1] / ray[0], ray[2] / ray[0]]
        if abs(yaw_error) > yaw_tolerance:
            errors[0] = 0.0  # Align with the plane before approaching it.
    values = [max(-limit, min(limit, gain * error))
              if abs(error) > deadband else 0.0
              for error, gain, limit in zip(errors, gains, limits)]
    (command.linear.x, command.linear.y, command.linear.z,
     command.angular.z) = values
    return command


class CircleTracker:
    def __init__(self):
        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.latest = None
        self.received_at = 0.0
        self.camera_info = None
        self.qr_detector = cv2.QRCodeDetector()
        self.qr_content = rospy.get_param('~qr_content', 'nwpu')
        self.qr_min_side = float(rospy.get_param('~qr_min_side_px', 40.0))
        self.qr_max_error = float(rospy.get_param('~qr_max_reprojection_error', 2.5))
        self.qr_plane_offset = math.radians(float(
            rospy.get_param('~qr_plane_yaw_offset_deg', 0.0)))
        self.yaw_filter_alpha = float(rospy.get_param('~yaw_filter_alpha', 0.35))
        self.camera_pitch = float(rospy.get_param('~camera_pitch_deg', 0.0))
        self.camera_yaw = float(rospy.get_param('~camera_yaw_deg', 0.0))
        self.yaw_tolerance = math.radians(float(
            rospy.get_param('~yaw_tolerance_deg', 10.0)))
        self.width = int(rospy.get_param('~image_width', 360))
        self.height = int(rospy.get_param('~image_height', 270))
        self.target_radius = float(rospy.get_param('~target_radius', 80.0))
        self.min_radius = int(rospy.get_param('~min_radius', 20))
        self.max_radius = int(rospy.get_param('~max_radius', 120))
        self.threshold = float(rospy.get_param('~hough_threshold', 30.0))
        self.timeout = float(rospy.get_param('~image_timeout', 0.5))
        self.deadband = float(rospy.get_param('~deadband', 0.05))
        self.gains = tuple(float(rospy.get_param('~' + name, default))
                           for name, default in (
                               ('forward_kp', 0.3), ('lateral_kp', 0.3),
                               ('vertical_kp', 0.3),
                               ('yaw_kp', 0.6)))
        self.limits = tuple(float(rospy.get_param('~' + name, default))
                            for name, default in (
                                ('max_forward_speed', 0.2),
                                ('max_lateral_speed', 0.2),
                                ('max_vertical_speed', 0.2),
                                ('max_yaw_speed', 0.5)))
        self.control = rospy.get_param('~enable_control', True)
        self.display = rospy.get_param('~show_image', True)
        numbers = (self.target_radius, self.threshold, self.timeout,
                   self.deadband, self.qr_min_side, self.qr_max_error,
                   self.qr_plane_offset, self.yaw_filter_alpha, self.camera_pitch,
                   self.camera_yaw, self.yaw_tolerance) + self.gains + self.limits
        if (not all(math.isfinite(value) for value in numbers)
                or self.width <= 0 or self.height <= 0
                or self.target_radius <= 0 or self.threshold <= 0
                or self.timeout <= 0 or self.qr_min_side <= 0
                or self.qr_max_error <= 0
                or not 0 < self.yaw_filter_alpha <= 1
                or not -math.pi / 4 < self.qr_plane_offset < math.pi / 4
                or not isinstance(self.qr_content, str) or not self.qr_content
                or not 0 <= self.deadband < 1
                or not -60 < self.camera_pitch < 60
                or not -60 < self.camera_yaw < 60
                or not 0 < self.yaw_tolerance < math.pi / 2
                or not 0 < self.min_radius < self.max_radius
                or min(self.gains + self.limits) < 0):
            raise ValueError('Invalid circle tracker dimensions or control parameters')
        self.velocity_pub = rospy.Publisher('cmd_vel', Twist, queue_size=1)
        # Same convention as rmtt_circle_detection.py: center x/y, width=radius.
        self.circle_pub = rospy.Publisher('circle_msg', RegionOfInterest,
                                         queue_size=1)
        self.subscriber = rospy.Subscriber('image_raw', Image, self.callback,
                                           queue_size=1, buff_size=2**24)
        self.info_subscriber = rospy.Subscriber(
            'camera_info', CameraInfo, self.info_callback, queue_size=1)
        rospy.loginfo('Circle QR tracking: content=%s, pitch=%s deg, yaw=%s deg',
                      self.qr_content, self.camera_pitch, self.camera_yaw)

    def info_callback(self, message):
        if (message.width <= 0 or message.height <= 0
                or len(message.K) != 9 or message.K[0] <= 0 or message.K[4] <= 0
                or not all(math.isfinite(v) for v in list(message.K) + list(message.D))
                or message.distortion_model not in ('', 'plumb_bob', 'rational_polynomial')
                or len(message.D) not in (0, 4, 5, 8, 12, 14)):
            rospy.logwarn_throttle(5, 'Invalid or unsupported camera_info')
            with self.lock:
                self.camera_info = None
            return
        target_x, target_y = aim_pixel(message, self.width, self.height,
                                      self.camera_pitch, self.camera_yaw)
        if not (0 <= target_x < self.width and 0 <= target_y < self.height):
            rospy.logwarn_throttle(5, 'Mount compensation puts aim point outside image; stopping')
            with self.lock:
                self.camera_info = None
            return
        with self.lock:
            self.camera_info = message

    def callback(self, message):
        try:
            image = self.bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')
        except CvBridgeError as error:
            rospy.logwarn_throttle(5, 'Image conversion failed: %s', error)
            return
        with self.lock:
            self.latest = image
            self.received_at = time.monotonic()

    def run(self):
        font_dir = '/usr/share/fonts/truetype/dejavu'
        if (not os.path.isdir(os.environ.get('QT_QPA_FONTDIR', ''))
                and os.path.isdir(font_dir)):
            os.environ['QT_QPA_FONTDIR'] = font_dir
        last_processed = None
        circle = None
        image = None
        qr_pose = None
        filtered_yaw = None
        pose_info = None
        try:
            while not rospy.is_shutdown():
                started = time.monotonic()
                with self.lock:
                    frame, received_at = self.latest, self.received_at
                    info = self.camera_info
                fresh = frame is not None and started - received_at < self.timeout
                if fresh and (received_at != last_processed or info is not pose_info):
                    image = cv2.resize(frame, (self.width, self.height))
                    qr_pose = None
                    if info is not None:
                        qr_pose = detect_qr_pose(
                            self.qr_detector, frame, info, self.qr_content,
                            self.camera_pitch, self.camera_yaw,
                            self.qr_min_side, self.qr_max_error)
                    qr_center = None
                    if qr_pose is not None:
                        center = np.mean(qr_pose['corners'], axis=0)
                        qr_center = (center[0] * self.width / frame.shape[1],
                                     center[1] * self.height / frame.shape[0])
                    circle = find_circle(image, self.min_radius,
                                         self.max_radius, self.threshold, qr_center)
                    if qr_pose is None:
                        filtered_yaw = None
                    else:
                        yaw = qr_pose['yaw'] - self.qr_plane_offset
                        yaw = (yaw + math.pi / 2) % math.pi - math.pi / 2
                        if filtered_yaw is None:
                            filtered_yaw = yaw
                        else:
                            delta = (yaw - filtered_yaw + math.pi / 2) % math.pi - math.pi / 2
                            filtered_yaw += self.yaw_filter_alpha * delta
                            filtered_yaw = (filtered_yaw + math.pi / 2) % math.pi - math.pi / 2
                    last_processed = received_at
                    pose_info = info
                # QR and circle estimates belong to the same captured frame.
                yaw_error = filtered_yaw
                if not fresh or time.monotonic() - received_at >= self.timeout:
                    circle = None
                    qr_pose = None
                    filtered_yaw = None
                    yaw_error = None
                ray = None
                if circle is not None and info is not None:
                    ray = circle_ray(circle, info, self.width, self.height,
                                     self.camera_pitch, self.camera_yaw)
                if info is None:
                    yaw_error = None
                    rospy.logwarn_throttle(5, 'Waiting for valid camera_info')
                if yaw_error is None:
                    rospy.logwarn_throttle(5, 'No valid target QR pose or stale image; stopping')
                roi = RegionOfInterest()
                if circle is not None:
                    roi.x_offset, roi.y_offset, roi.width = (
                        max(0, int(round(value))) for value in circle)
                self.circle_pub.publish(roi)
                if self.control:
                    self.velocity_pub.publish(tracking_velocity(
                        circle, ray, yaw_error, self.target_radius,
                        self.gains, self.limits, self.deadband,
                        self.yaw_tolerance))
                if self.display and image is not None:
                    preview = image.copy()
                    if circle is not None:
                        x, y, radius = (int(round(value)) for value in circle)
                        cv2.circle(preview, (x, y), radius, (0, 255, 0), 2)
                        cv2.circle(preview, (x, y), 3, (0, 255, 255), -1)
                    if info is not None:
                        goal = aim_pixel(info, self.width, self.height,
                                         self.camera_pitch, self.camera_yaw)
                        cv2.drawMarker(preview, tuple(int(round(v)) for v in goal),
                                       (255, 0, 0), cv2.MARKER_CROSS, 15, 1)
                    if qr_pose is not None:
                        corners = np.array(qr_pose['corners'], dtype=np.float64).copy()
                        corners[:, 0] *= self.width / frame.shape[1]
                        corners[:, 1] *= self.height / frame.shape[0]
                        cv2.polylines(preview, [np.rint(corners).astype(np.int32)],
                                      True, (255, 0, 255), 2)
                    label = ('QR lost/invalid: STOP' if yaw_error is None else
                             'Plane yaw: {:.1f} deg'.format(math.degrees(yaw_error)))
                    cv2.putText(preview, label, (10, 25),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
                    cv2.imshow('Circle tracker', preview)
                    if cv2.waitKey(1) & 0xff in (27, ord('q')):
                        rospy.signal_shutdown('Circle tracker closed')
                time.sleep(max(0.0, 0.05 - (time.monotonic() - started)))
        finally:
            self.subscriber.unregister()
            self.info_subscriber.unregister()
            if self.control:
                self.velocity_pub.publish(Twist())
            if self.display:
                cv2.destroyAllWindows()


if __name__ == '__main__':
    rospy.init_node('circle_tracker')
    CircleTracker().run()
