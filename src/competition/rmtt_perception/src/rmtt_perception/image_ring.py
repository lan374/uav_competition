"""Image-only ring measurements. No map pose or 3-D normal estimation."""
import math

import cv2
import numpy as np


class RingImageDetector:
    def __init__(self, settings, camera, border_px=8):
        e = settings['ellipse_detection']
        self.hough_threshold = e.get('hough_threshold')
        if self.hough_threshold is not None and (not math.isfinite(self.hough_threshold) or self.hough_threshold <= 0):
            raise ValueError('detection/hough_threshold must be positive')
        self.hough_min_radius = e.get('min_radius_px', 60)
        self.hough_max_radius = e.get('max_radius_px', 120)
        if (isinstance(self.hough_min_radius, bool) or isinstance(self.hough_max_radius, bool)
                or not isinstance(self.hough_min_radius, int) or not isinstance(self.hough_max_radius, int)
                or not 0 < self.hough_min_radius < self.hough_max_radius):
            raise ValueError('Circle radii must be positive integer pixels with min < max')
        self.circle_threshold = e.get('circle_confidence_threshold')
        if self.circle_threshold is not None and (isinstance(self.circle_threshold, bool)
                or not 0 < self.circle_threshold <= 1):
            raise ValueError('detection/circle_confidence_threshold must be in (0, 1]')
        self.enable_tracking = e.get('enable_tracking', True)
        if not isinstance(self.enable_tracking, bool):
            raise ValueError('detection/enable_tracking must be a boolean')
        self.cfg = dict(coarse_width=e['coarse_image_width_px'],
                        min_ellipse_axis=e['min_minor_axis_px'],
                        min_ellipse_ratio=e['min_axis_ratio'],
                        ellipse_fit_error=e['max_normalized_fit_error'],
                        min_contour_fraction=e['min_contour_fraction'])
        if camera.get('distortion_model') != 'plumb_bob':
            raise ValueError('Only plumb_bob camera distortion is supported')
        self.width, self.height = int(camera['image_width']), int(camera['image_height'])
        original_k = np.asarray(camera['camera_matrix']['data'], dtype=float).reshape(3, 3)
        distortion = np.asarray(camera['distortion_coefficients']['data'], dtype=float)
        if (not np.all(np.isfinite(original_k)) or not np.all(np.isfinite(distortion))
                or min(original_k[0, 0], original_k[1, 1]) <= 0):
            raise ValueError('Camera calibration contains non-finite values')
        self.raw_k, self.distortion = original_k.copy(), distortion.copy()
        focal = math.sqrt(original_k[0, 0] * original_k[1, 1])
        self.K = original_k.copy()
        self.K[0, 0] = self.K[1, 1] = focal
        # Equal focal lengths make an upright, frontal circle circular in pixels.
        self.map_x, self.map_y = cv2.initUndistortRectifyMap(
            original_k, distortion, np.eye(3), self.K,
            (self.width, self.height), cv2.CV_32FC1)
        self.rotation = np.asarray(settings['camera_extrinsics']['rotation_matrix'], dtype=float)
        pitch = math.radians(settings['camera_extrinsics'].get('mount_pitch_down_deg', 0.0))
        c, s = math.cos(pitch), math.sin(pitch)
        self.rotation = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]) @ self.rotation
        self.translation = np.asarray(settings['camera_extrinsics']['translation_m'], dtype=float)
        if (self.rotation.shape != (3, 3) or self.translation.shape != (3,)
                or not np.all(np.isfinite(self.translation))
                or not np.allclose(self.rotation.T @ self.rotation, np.eye(3), atol=1e-5)
                or not np.isclose(np.linalg.det(self.rotation), 1.0)):
            raise ValueError('Invalid camera-to-body extrinsics')
        self.border = border_px
        self.last = None
        self.velocity = np.zeros(2)
        self.track_id = 0
        self.last_frame_stamp = float('-inf')
        self.memory_s = settings.get('tracking_memory_s', 1.2)
        self.valid = cv2.remap(np.full((self.height, self.width), 255, np.uint8),
                              self.map_x, self.map_y, cv2.INTER_NEAREST)
        self.canny_low = e.get('canny_low', 20)
        self.canny_high = e.get('canny_high', 60)
        if not 0 < self.canny_low < self.canny_high <= 255:
            raise ValueError('detection Canny thresholds must satisfy 0 < low < high <= 255')
        self.reason = 'Waiting for a grayscale image'

    def reset(self, keep_clock=False):
        """Forget identity only on explicit reset or expired tracking memory."""
        self.last = None
        self.velocity = np.zeros(2)
        if not keep_clock:
            self.last_frame_stamp = float('-inf')

    @staticmethod
    def coordinates(ellipse, points):
        center, axes, angle = ellipse
        a = math.radians(angle)
        rot = np.array([[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]])
        local = (points - center) @ rot.T / (np.asarray(axes) / 2)
        return local, rot

    def fit(self, points):
        if len(points) < 5:
            return None
        ellipse = cv2.fitEllipse(np.ascontiguousarray(points, np.float32).reshape(-1, 1, 2))
        center, axes, angle = ellipse
        if (not np.all(np.isfinite([*center, *axes, angle])) or min(axes) <= 0
                or min(axes) < self.cfg['min_ellipse_axis']
                or min(axes) / max(axes) < self.cfg['min_ellipse_ratio']):
            return None
        return ellipse

    def fit_gray_contour(self, contour, scale=1.0):
        """Fit large contours, trimming marker/support outliers; bounded recovery."""
        points = contour.reshape(-1, 2).astype(np.float32)
        if len(points) < 20 or max(np.ptp(points, axis=0)) < self.cfg['min_ellipse_axis']:
            return []
        points = points[::max(1, len(points) // 240)]
        results = []
        ellipse = self.fit(points)
        # Trim a minority of non-elliptic points, e.g. the marker across the rim.
        for _ in range(3):
            if ellipse is None:
                break
            results.append(ellipse)
            local, _ = self.coordinates(ellipse, points)
            residual = np.abs(np.linalg.norm(local, axis=1) - 1)
            keep = residual <= max(0.015, float(np.quantile(residual, 0.75)))
            if np.mean(residual) < 0.015:
                break
            ellipse = self.fit(points[keep])
        # Only large contours arrive here. Arc subsets recover interrupted rims
        # without thousands of randomized fits on tiny checkerboard components.
        if not results or np.mean(np.abs(np.linalg.norm(
                self.coordinates(results[0], points)[0], axis=1) - 1)) > 0.03:
            rng = np.random.RandomState(0)
            for _ in range(16):
                proposal = self.fit(points[rng.choice(len(points), 5, replace=False)])
                if proposal is None:
                    continue
                local, _ = self.coordinates(proposal, points)
                keep = np.abs(np.linalg.norm(local, axis=1) - 1) < 0.025
                if np.count_nonzero(keep) >= max(20, len(points) * 0.45):
                    fitted = self.fit(points[keep])
                    if fitted is not None:
                        results.append(fitted)
        return [((e[0][0] / scale, e[0][1] / scale),
                 (e[1][0] / scale, e[1][1] / scale), e[2]) for e in results]

    def evidence(self, ellipse, points, gradients, shape):
        """Current curved-edge support; squares must not count as ellipse rims."""
        center, axes, _ = ellipse
        if (max(axes) > 2 * max(shape) or not 0 <= center[0] < shape[1]
                or not 0 <= center[1] < shape[0]):
            return None
        roundness = min(axes) / max(axes)
        if self.circle_threshold is not None:
            # Score the original shape before fitting a circular outline.
            diameter = float(np.mean(axes))
            ellipse = (center, (diameter, diameter), 0.0)
            axes = ellipse[1]
        local, rot = self.coordinates(ellipse, points)
        residual = np.abs(np.linalg.norm(local, axis=1) - 1)
        radial = residual < max(0.02, 2.0 / (min(axes) / 2))
        normals = (local / (np.asarray(axes) / 2)) @ rot
        alignment = np.abs(np.sum(normals * gradients, axis=1)) / np.maximum(
            np.linalg.norm(normals, axis=1) * np.linalg.norm(gradients, axis=1), 1e-9)
        mask = radial & (alignment > 0.95)
        if np.count_nonzero(mask) < 20 or np.mean(alignment[radial] > 0.95) < 0.5:
            return None
        angles = np.arctan2(local[mask, 1], local[mask, 0])
        bins = np.floor((angles + math.pi) * 36 / (2 * math.pi)).astype(int) % 36
        # An isolated tangent pixel on a square corner is not a visible arc.
        coverage = np.count_nonzero(np.bincount(bins, minlength=36) >= 2) / 36.0
        error = float(np.mean(residual[mask]))
        confidence = float(roundness * coverage * max(0.0, 1.0 - error))
        if self.circle_threshold is not None:
            if confidence < self.circle_threshold:
                return None
        elif (coverage < self.cfg['min_contour_fraction']
                or error > self.cfg['ellipse_fit_error']):
            return None
        return dict(ellipse=ellipse, coverage=coverage, fit_error=error,
                    circle_confidence=confidence)

    def edges(self, gray, valid=None):
        scale = min(1.0, self.cfg['coarse_width'] / gray.shape[1])
        small = cv2.resize(gray, None, fx=scale, fy=scale)
        blurred = cv2.GaussianBlur(small, (5, 5), 0)
        edges = cv2.Canny(blurred, self.canny_low, self.canny_high)
        if valid is not None:
            mask = cv2.resize(valid, (small.shape[1], small.shape[0]), interpolation=cv2.INTER_NEAREST)
            edges[mask < 255] = 0
        y, x = np.nonzero(edges)
        points = np.column_stack((x, y)).astype(float)
        gradients = np.column_stack((cv2.Sobel(blurred, cv2.CV_32F, 1, 0)[y, x],
                                     cv2.Sobel(blurred, cv2.CV_32F, 0, 1)[y, x]))
        return small, edges, points, gradients, scale

    def refine(self, ellipse, points, gradients, shape):
        """Associate visible edge points near the previous ellipse, then refit."""
        original = ellipse
        for band in (0.12, 0.06, 0.03):
            local, rot = self.coordinates(ellipse, points)
            normals = (local / (np.asarray(ellipse[1]) / 2)) @ rot
            alignment = np.abs(np.sum(normals * gradients, axis=1)) / np.maximum(
                np.linalg.norm(normals, axis=1) * np.linalg.norm(gradients, axis=1), 1e-9)
            mask = (np.abs(np.linalg.norm(local, axis=1) - 1) < max(band, 3 / min(ellipse[1]))) & (alignment > 0.95)
            if np.count_nonzero(mask) < 20:
                return None
            fitted = self.fit(points[mask])
            if fitted is None:
                return None
            ellipse = fitted
        if (np.linalg.norm(np.asarray(ellipse[0]) - original[0]) > 0.20 * max(original[1])
                or np.max(np.abs(np.log(np.sort(ellipse[1]) / np.sort(original[1])))) > 0.25):
            return None
        return self.evidence(ellipse, points, gradients, shape)

    def candidates(self, small, edges, points, gradients):
        contours = cv2.findContours(edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)[-2]
        # Spatial extent, not contour area: open arcs have almost zero area.
        large = [c for c in contours if len(c) >= 20 and
                 max(cv2.boundingRect(c)[2:]) >= self.cfg['min_ellipse_axis']]
        large.sort(key=lambda c: max(cv2.boundingRect(c)[2:]), reverse=True)
        candidates = []
        gradient_image = np.zeros((*small.shape, 2), np.float32)
        gradient_image[points[:, 1].astype(int), points[:, 0].astype(int)] = gradients
        for contour in large[:24]:
            contour_points = contour[:, 0, :]
            contour_gradients = gradient_image[contour_points[:, 1], contour_points[:, 0]]
            for ellipse in self.fit_gray_contour(contour):
                found = self.evidence(ellipse, contour_points, contour_gradients, small.shape)
                if found is not None and found['coverage'] >= 0.65:
                    candidates.append(found)
        # Hough is a recovery route, not a mandatory per-frame global search.
        if not candidates or max(c['coverage'] for c in candidates) < 0.85:
            circles = cv2.HoughCircles(small, cv2.HOUGH_GRADIENT, 1.2, 40,
                                      param1=self.canny_high, param2=65,
                                      minRadius=max(8, int(self.cfg['min_ellipse_axis'] / 2)),
                                      maxRadius=min(small.shape) // 2)
            if circles is not None:
                for x, y, r in circles[0][:8]:
                    # Hough suppresses concentric circles. Also seed radii at
                    # observed radial edge peaks so it cannot hide the inner
                    # outline behind a stronger outer rim. No radius ratio or
                    # second rim is required; each proposal proves its own fit.
                    delta = points - (x, y)
                    radii = np.linalg.norm(delta, axis=1)
                    alignment = np.abs(np.sum(delta * gradients, axis=1)) / np.maximum(
                        radii * np.linalg.norm(gradients, axis=1), 1e-9)
                    minimum = max(8, int(self.cfg['min_ellipse_axis'] / 2))
                    mask = (radii >= minimum) & (radii <= r * 1.1) & (alignment > 0.95)
                    histogram = np.bincount(np.rint(radii[mask]).astype(int), minlength=int(r * 1.1) + 2)
                    smooth = np.convolve(histogram, np.ones(5) / 5, 'same')
                    peaks = [i for i in range(minimum, len(histogram) - 1)
                             if smooth[i] >= smooth[i - 1] and smooth[i] > smooth[i + 1]]
                    peaks.sort(key=lambda i: smooth[i] / i, reverse=True)
                    for radius in [r] + peaks[:2]:
                        found = self.refine(((x, y), (2 * radius, 2 * radius), 0), points, gradients, small.shape)
                        if found is not None and found['coverage'] >= 0.65:
                            candidates.append(found)
        candidates.sort(key=lambda c: c['coverage'] - c['fit_error'], reverse=True)
        unique = []
        for item in candidates:
            e = item['ellipse']
            if not any(np.linalg.norm(np.asarray(e[0]) - o['ellipse'][0]) < 0.04 * max(e[1])
                       and np.max(np.abs(np.log(np.sort(e[1]) / np.sort(o['ellipse'][1])))) < 0.05
                       for o in unique):
                unique.append(item)
        return unique

    @staticmethod
    def scaled(ellipse, factor):
        return (tuple(np.asarray(ellipse[0]) * factor), tuple(np.asarray(ellipse[1]) * factor), ellipse[2])

    def choose(self, candidates, previous=None):
        if not candidates:
            return None
        if previous is not None:
            def distance(item):
                e = item['ellipse']
                return (np.linalg.norm(np.asarray(e[0]) - previous[0]) / max(previous[1])
                        + np.max(np.abs(np.log(np.sort(e[1]) / np.sort(previous[1])))))
            nearby = [c for c in candidates if distance(c) < 0.35]
            return min(nearby, key=distance) if nearby else None
        strongest = max(candidates, key=lambda c: np.prod(c['ellipse'][1]) * c['coverage'] ** 2)
        # Prefer the inner visible outline when several usable concentric rims
        # exist. A single outline is sufficient; no physical radius ratio/pair.
        e = strongest['ellipse']
        concentric = [c for c in candidates if np.linalg.norm(np.asarray(c['ellipse'][0]) - e[0]) < 0.08 * max(e[1])]
        return min(concentric, key=lambda c: np.prod(c['ellipse'][1]))

    def gray_rings(self, image):
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
        small, edges, points, gradients, scale = self.edges(gray)
        selected = self.choose(self.candidates(small, edges, points, gradients))
        self.reason = '' if selected else 'No circle above confidence threshold'
        return ([dict(selected, ellipse=self.scaled(selected['ellipse'], 1 / scale))] if selected else []), cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)

    def aim_pixel(self):
        """Body-forward ray projected into the undistorted camera image."""
        ray = self.rotation.T @ np.array([1.0, 0.0, 0.0])
        if ray[2] <= 0:
            raise ValueError('Camera mounting puts body-forward behind the image')
        pixel = self.K @ ray
        return pixel[:2] / pixel[2]

    def detect_hough(self, bgr, stamp):
        """Original rmtt_circle_detection.py pipeline; no image rectification."""
        if not self.enable_tracking or (self.last is not None and stamp - self.last['stamp'] > self.memory_s):
            self.reset(keep_clock=True)
        # Match the example: resize raw image first, grayscale, median filter,
        # HoughCircles, round candidates, then select the largest circle.
        image = cv2.resize(bgr, (360, 270))
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
        circles = cv2.HoughCircles(cv2.medianBlur(gray, 5), cv2.HOUGH_GRADIENT,
                                  dp=1, minDist=70, param1=50,
                                  param2=self.hough_threshold, minRadius=self.hough_min_radius,
                                  maxRadius=self.hough_max_radius)
        image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR) if image.ndim == 2 else image.copy()
        forward = self.rotation.T @ np.array([1.0, 0.0, 0.0])
        projected, _ = cv2.projectPoints(forward.reshape(1, 1, 3), np.zeros(3), np.zeros(3),
                                         self.raw_k, self.distortion)
        aim = projected[0, 0] * (360 / self.width, 270 / self.height)
        cv2.drawMarker(image, tuple(np.rint(aim).astype(int)), (255, 0, 0), cv2.MARKER_CROSS, 15, 1)
        if circles is None:
            self.reason = 'No Hough circle detected'
            return None, image
        rounded = np.uint16(np.around(circles))[0]
        candidates = rounded.astype(float) * (self.width / 360, self.height / 270, self.width / 360)
        if self.enable_tracking and self.last is not None:
            previous_center = np.array([self.last['u'], self.last['v']])
            previous_radius = self.last['diameter_px'] / 2
            chosen = min(candidates, key=lambda c:
                         np.linalg.norm(c[:2] - previous_center) / previous_radius
                         + abs(c[2] - previous_radius) / previous_radius)
        else:
            chosen = max(candidates, key=lambda c: c[2])
        u, v, radius = chosen
        if self.enable_tracking and self.last is None:
            self.track_id += 1
        # Detection stays in the original image. Only convert its selected center
        # to a body-frame ray for the existing horizontal controller.
        normalized = cv2.undistortPoints(np.array([[[u, v]]], dtype=np.float64),
                                          self.raw_k, self.distortion)[0, 0]
        ray = self.rotation @ np.array([*normalized, 1.0])
        if ray[0] <= 0:
            self.reason = 'Circle ray is behind the aircraft'
            return None, image
        observation = dict(stamp=float(stamp), u=u, v=v, diameter_px=2 * radius,
                           roundness=1.0, ellipse=((u, v), (2 * radius, 2 * radius), 0.0),
                           bearing=math.atan2(ray[1], ray[0]),
                           elevation=math.atan2(ray[2], math.hypot(ray[0], ray[1])),
                           track_id=self.track_id if self.enable_tracking else None,
                           tracking_mode='hough', tracking_enabled=self.enable_tracking,
                           aim_u=float(aim[0] * self.width / 360),
                           aim_v=float(aim[1] * self.height / 270))
        self.last = observation if self.enable_tracking else None
        self.reason = ''
        for x, y, r in rounded:
            cv2.circle(image, (int(x), int(y)), int(r), (0, 255, 0), 2)
            cv2.circle(image, (int(x), int(y)), 2, (0, 255, 255), 2)
        cv2.putText(image, 'cx=%d cy=%d r=%d' % (
            round(u * 360 / self.width), round(v * 270 / self.height), round(radius * 360 / self.width)),
            (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
        return observation, image

    def detect(self, bgr, stamp, level_from_body=None):
        if bgr.shape[:2] != (self.height, self.width):
            raise ValueError('Image resolution differs from camera calibration')
        if stamp <= self.last_frame_stamp:
            self.reason = 'Image timestamp is not newer than the previous frame'
            return None, cv2.cvtColor(bgr, cv2.COLOR_GRAY2BGR) if bgr.ndim == 2 else bgr.copy()
        self.last_frame_stamp = stamp
        if self.hough_threshold is not None:
            return self.detect_hough(bgr, stamp)
        if not self.enable_tracking:
            # Independent detections retain only the input timestamp guard.
            self.reset(keep_clock=True)
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY) if bgr.ndim == 3 else bgr
        gray = cv2.remap(gray, self.map_x, self.map_y, cv2.INTER_LINEAR)
        tilt = np.eye(3) if level_from_body is None else level_from_body
        homography = self.K @ (self.rotation.T @ tilt @ self.rotation) @ np.linalg.inv(self.K)
        gray = cv2.warpPerspective(gray, homography, (self.width, self.height))
        valid = cv2.warpPerspective(self.valid, homography, (self.width, self.height), flags=cv2.INTER_NEAREST)
        valid = cv2.erode(valid, np.ones((5, 5), np.uint8))
        small, edges, points, gradients, scale = self.edges(gray, valid)
        if self.last is not None and stamp - self.last['stamp'] > self.memory_s:
            self.reset(keep_clock=True)
        previous = None
        selected = None
        mode = 'detect'
        if self.last is not None:
            previous = self.scaled(self.last['ellipse'], scale)
            dt = min(0.25, stamp - self.last['stamp'])
            previous = (tuple(np.asarray(previous[0]) + self.velocity * dt * scale), previous[1], previous[2])
            # Only current-image points in the target's neighbourhood enter the
            # fast tracker; prediction is never returned as an observation.
            radius = max(previous[1]) * 0.65
            region = np.all(np.abs(points - previous[0]) < radius, axis=1)
            selected = self.refine(previous, points[region], gradients[region], small.shape)
            mode = 'track'
        if selected is None:
            selected = self.choose(self.candidates(small, edges, points, gradients), previous)
            mode = ('reacquire' if previous is not None else 'detect') if self.enable_tracking else 'detect_only'
        image = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        if selected is None:
            self.reason = 'Target temporarily unobserved; retaining identity' if self.last is not None else 'No circle above confidence threshold'
            cv2.putText(image, self.reason, (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 180, 255), 1)
            return None, image
        ellipse = self.scaled(selected['ellipse'], 1 / scale)
        (u, v), axes, _ = ellipse
        camera_ray = np.array([(u - self.K[0, 2]) / self.K[0, 0], (v - self.K[1, 2]) / self.K[1, 1], 1.0])
        body_ray = self.rotation @ camera_ray
        if body_ray[0] <= 0:
            self.reason = 'Target ray is behind the aircraft'
            return None, image
        if not self.enable_tracking:
            identity = None
        elif self.last is None:
            self.track_id += 1
            self.velocity = np.zeros(2)
            identity = self.track_id
        else:
            dt = stamp - self.last['stamp']
            speed = (np.asarray((u, v)) - (self.last['u'], self.last['v'])) / dt
            self.velocity = 0.5 * self.velocity + 0.5 * speed
            identity = self.track_id
        observation = dict(stamp=float(stamp), u=float(u), v=float(v),
                           diameter_px=float(max(axes)), roundness=float(min(axes) / max(axes)),
                           bearing=math.atan2(body_ray[1], body_ray[0]),
                           elevation=math.atan2(body_ray[2], math.hypot(body_ray[0], body_ray[1])),
                           ellipse=ellipse, track_id=identity, tracking_mode=mode,
                           tracking_enabled=self.enable_tracking,
                           coverage=selected['coverage'], fit_error=selected['fit_error'],
                           circle_confidence=selected['circle_confidence'])
        self.last, self.reason = observation if self.enable_tracking else None, ''
        cv2.ellipse(image, ellipse, (0, 255, 0), 2)
        cv2.circle(image, (round(u), round(v)), 4, (0, 0, 255), -1)
        cv2.putText(image, 'id=%s %s bearing=%+.2f deg confidence=%.2f' % (
            identity if identity is not None else '-', mode, math.degrees(observation['bearing']), selected['circle_confidence']),
            (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 1)
        return observation, image
