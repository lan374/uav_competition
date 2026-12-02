"""QR and circle geometry, extracted from the tested circle tracker."""
import math
import cv2
import numpy as np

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
                candidates.append((error, yaw, rotation[:, 2].copy()))
    except cv2.error:
        return None
    if not candidates:
        return None
    candidates.sort(key=lambda item: item[0])
    error, yaw, normal = candidates[0]
    if error > max_error:
        return None
    if len(candidates) > 1:
        other_error, other_yaw, _ = candidates[1]
        difference = abs((yaw - other_yaw + math.pi / 2) % math.pi - math.pi / 2)
        if difference > math.radians(10) and other_error <= 1.5 * max(error, 0.1):
            return None  # Equally plausible but conflicting plane normals.
    if normal[2] < 0:
        normal = -normal
    return yaw, error, normal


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
    return {'yaw': result[0], 'error': result[1], 'corners': matches[0], 'normal': result[2]}

