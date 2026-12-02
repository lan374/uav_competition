"""利用已知尺寸的竖直圆环椭圆估计圆心与平面法向。

相机光学坐标为右、下、前。圆环圆心高度已知，圆环平面保持竖直，
因此只优化圆心 world x/y 和圆环法向 yaw，不依赖二维码。
"""

import math

import cv2
import numpy as np


def plane_angle(first, second):
    """计算两个无方向平面法向之间的最小夹角。"""
    return abs(math.atan2(math.sin(2.0 * (first - second)),
                          math.cos(2.0 * (first - second))) / 2.0)


class GateVision:
    def __init__(self, config, camera):
        self.cfg = config
        self.width, self.height = camera['image_width'], camera['image_height']
        self.K = np.array(camera['camera_matrix']['data'], dtype=float).reshape(3, 3)
        self.D = np.array(camera['distortion_coefficients']['data'], dtype=float)
        if camera.get('distortion_model') != 'plumb_bob':
            raise ValueError('当前仅支持 plumb_bob 相机畸变模型')
        if (not np.all(np.isfinite(self.K)) or not np.all(np.isfinite(self.D))
                or min(self.K[0, 0], self.K[1, 1]) <= 0.0):
            raise ValueError('相机标定参数无效')
        if not (0.0 < config['ring_inner_radius'] < config['ring_outer_radius']):
            raise ValueError('圆环内外半径无效')
        if config['yaw_sample_count'] < 12 or config['refinement_steps'] < 1:
            raise ValueError('圆环位姿搜索参数无效')
        self.circle_angles = np.linspace(
            0.0, 2.0 * math.pi, config['circle_sample_count'], endpoint=False
        )

    @staticmethod
    def _ellipse_radial_error(contour, ellipse):
        """计算轮廓点相对拟合椭圆的无量纲径向误差。"""
        (center_x, center_y), (width, height), degrees = ellipse
        angle = math.radians(degrees)
        rotation = np.array([
            [math.cos(angle), math.sin(angle)],
            [-math.sin(angle), math.cos(angle)],
        ])
        coordinates = (contour[:, 0, :] - [center_x, center_y]) @ rotation.T
        radial = np.sqrt(
            (coordinates[:, 0] / (width / 2.0)) ** 2
            + (coordinates[:, 1] / (height / 2.0)) ** 2
        )
        return float(np.mean(np.abs(radial - 1.0)))

    def _fit_contour(self, contour, scale):
        if len(contour) < 20:
            return None
        ellipse = cv2.fitEllipse(contour)
        (_, _), (width, height), _ = ellipse
        if (min(width, height) < self.cfg['min_ellipse_axis']
                or min(width, height) / max(width, height) < self.cfg['min_ellipse_ratio']):
            return None
        if max(width, height) > 1.3 * max(self.width * scale, self.height * scale):
            return None
        if self._ellipse_radial_error(contour, ellipse) > self.cfg['ellipse_fit_error']:
            return None
        perimeter = math.pi * (width + height) / 2.0
        if cv2.arcLength(contour, True) < self.cfg['min_contour_fraction'] * perimeter:
            return None
        (center_x, center_y), _, degrees = ellipse
        return (
            (center_x / scale, center_y / scale),
            (width / scale, height / scale),
            degrees,
        )

    def ellipses(self, bgr):
        """返回椭圆观测；颜色分割时同时标记内圈或外圈半径。"""
        scale = min(1.0, self.cfg['coarse_width'] / bgr.shape[1])
        small = cv2.resize(bgr, None, fx=scale, fy=scale)
        observations = []
        if self.cfg['use_color_filter']:
            hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
            mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
            for lower, upper in self.cfg['hsv_ranges']:
                mask = cv2.bitwise_or(
                    mask,
                    cv2.inRange(hsv, np.asarray(lower, dtype=np.uint8),
                                np.asarray(upper, dtype=np.uint8)),
                )
            kernel_size = self.cfg['morphology_kernel']
            if kernel_size > 1:
                kernel = np.ones((kernel_size, kernel_size), dtype=np.uint8)
                mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
                mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
            contours, hierarchy = cv2.findContours(
                mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE
            )[-2:]
            hierarchy = hierarchy[0] if hierarchy is not None else None
            for index, contour in enumerate(contours):
                ellipse = self._fit_contour(contour, scale)
                if ellipse is None:
                    continue
                # CCOMP 中有父轮廓的是圆环内孔，其他轮廓按外边界处理。
                is_hole = hierarchy is not None and hierarchy[index][3] >= 0
                if self.cfg['inner_contour_only'] and not is_hole:
                    continue
                observations.append({
                    'ellipse': ellipse,
                    'radius': (self.cfg['ring_inner_radius'] if is_hole
                               else self.cfg['ring_outer_radius']),
                })
        else:
            gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
            edges = cv2.Canny(cv2.GaussianBlur(gray, (5, 5), 0), 50, 150)
            contours = cv2.findContours(
                edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE
            )[-2]
            for contour in contours:
                ellipse = self._fit_contour(contour, scale)
                if ellipse is not None:
                    observations.append({'ellipse': ellipse, 'radius': None})

        observations.sort(
            key=lambda item: item['ellipse'][1][0] * item['ellipse'][1][1],
            reverse=True,
        )
        unique = []
        for observation in observations:
            center, axes, _ = observation['ellipse']
            duplicate = False
            for old in unique:
                old_center, old_axes, _ = old['ellipse']
                same_boundary = (
                    np.linalg.norm(np.asarray(center) - old_center) < 0.05 * max(axes)
                    and abs(max(axes) - max(old_axes)) < 0.08 * max(axes)
                    and observation['radius'] == old['radius']
                )
                if same_boundary:
                    duplicate = True
                    break
            if not duplicate:
                unique.append(observation)
            if len(unique) >= self.cfg['max_ring_candidates']:
                break
        return unique

    def _initial_center(self, ellipse, radius, map_from_camera):
        """由椭圆长轴和已知半径给出非线性优化初值。"""
        center, axes, _ = ellipse
        major_radius_pixels = max(axes) / 2.0
        if major_radius_pixels <= 1.0:
            return None
        normalized = cv2.undistortPoints(
            np.asarray(center, dtype=np.float64).reshape(1, 1, 2), self.K, self.D
        ).reshape(2)
        focal = math.sqrt(self.K[0, 0] * self.K[1, 1])
        depth = focal * radius / major_radius_pixels
        camera_point = np.array([
            normalized[0] * depth, normalized[1] * depth, depth, 1.0
        ])
        center_in_map = (map_from_camera @ camera_point)[:3]
        center_in_map[2] = self.cfg['gate_center_height']
        return center_in_map

    def _project_circle(self, center, yaw, radius, camera_from_map):
        normal = np.array([math.cos(yaw), math.sin(yaw), 0.0])
        tangent = np.array([-normal[1], normal[0], 0.0])
        up = np.array([0.0, 0.0, 1.0])
        world_points = (
            center
            + radius * np.cos(self.circle_angles)[:, None] * tangent
            + radius * np.sin(self.circle_angles)[:, None] * up
        )
        homogeneous = np.column_stack((world_points, np.ones(len(world_points))))
        camera_points = (camera_from_map @ homogeneous.T).T[:, :3]
        if not np.all(np.isfinite(camera_points)) or np.min(camera_points[:, 2]) <= 0.05:
            return None
        return cv2.projectPoints(
            camera_points, np.zeros(3), np.zeros(3), self.K, self.D
        )[0].reshape(-1, 2)

    @staticmethod
    def _projection_error(projected, ellipse):
        """以像素近似量纲计算投影圆与观测椭圆的误差。"""
        center, axes, degrees = ellipse
        angle = math.radians(degrees)
        rotation = np.array([
            [math.cos(angle), math.sin(angle)],
            [-math.sin(angle), math.cos(angle)],
        ])
        coordinates = (projected - center) @ rotation.T
        radial = np.sqrt(
            (2.0 * coordinates[:, 0] / axes[0]) ** 2
            + (2.0 * coordinates[:, 1] / axes[1]) ** 2
        )
        return float(np.sqrt(np.mean((radial - 1.0) ** 2)) * min(axes) / 2.0)

    def _cost(self, parameters, ellipse, radius, camera_from_map):
        center = np.array([
            parameters[0], parameters[1], self.cfg['gate_center_height']
        ])
        projected = self._project_circle(
            center, parameters[2], radius, camera_from_map
        )
        if projected is None:
            return float('inf')
        return self._projection_error(projected, ellipse)

    def _refine(self, seed, ellipse, radius, camera_from_map):
        parameters = np.asarray(seed, dtype=float).copy()
        parameters[2] %= math.pi
        best = self._cost(parameters, ellipse, radius, camera_from_map)
        position_step = max(0.08, 0.35 * radius)
        yaw_step = math.pi / self.cfg['yaw_sample_count']
        for _ in range(self.cfg['refinement_steps']):
            # 圆心和法向存在耦合；在缩小步长前重复坐标搜索至本层收敛。
            for _iteration in range(5):
                improved = False
                for dimension, step in ((0, position_step), (1, position_step),
                                        (2, yaw_step)):
                    for direction in (-1.0, 1.0):
                        trial = parameters.copy()
                        trial[dimension] += direction * step
                        trial[2] %= math.pi
                        cost = self._cost(trial, ellipse, radius, camera_from_map)
                        if cost < best:
                            parameters, best = trial, cost
                            improved = True
                if not improved:
                    break
            position_step *= 0.5
            yaw_step *= 0.5
        return parameters, best

    def _observation_candidates(self, observation, map_from_camera):
        ellipse = observation['ellipse']
        radii = ([observation['radius']] if observation['radius'] is not None
                 else [self.cfg['ring_outer_radius'], self.cfg['ring_inner_radius']])
        camera_from_map = np.linalg.inv(map_from_camera)
        results = []
        for radius in radii:
            initial = self._initial_center(ellipse, radius, map_from_camera)
            if initial is None:
                continue
            yaw_values = np.linspace(
                0.0, math.pi, self.cfg['yaw_sample_count'], endpoint=False
            )
            scored = []
            for yaw in yaw_values:
                seed = np.array([initial[0], initial[1], yaw])
                scored.append((self._cost(seed, ellipse, radius, camera_from_map), seed))
            for _, seed in sorted(scored, key=lambda item: item[0])[:self.cfg['seed_count']]:
                parameters, error = self._refine(
                    seed, ellipse, radius, camera_from_map
                )
                center = np.array([
                    parameters[0], parameters[1], self.cfg['gate_center_height']
                ])
                if (not np.all(np.isfinite(center))
                        or np.linalg.norm(center - map_from_camera[:3, 3]) > self.cfg['max_distance']
                        or error > self.cfg['max_ring_reprojection_error']):
                    continue
                yaw = float(parameters[2])
                normal = np.array([math.cos(yaw), math.sin(yaw), 0.0])
                # 平面法向正负等价；统一选择从当前观察侧指向圆框的方向。
                if np.dot(normal, center - map_from_camera[:3, 3]) < 0.0:
                    yaw = math.atan2(-normal[1], -normal[0])
                duplicate = next((index for index, item in enumerate(results)
                                  if np.linalg.norm(center - item[0]) < 0.04
                                  and plane_angle(yaw, item[1]) < math.radians(3.0)), None)
                if duplicate is None:
                    results.append((center, yaw, error))
                elif error < results[duplicate][2]:
                    results[duplicate] = (center, yaw, error)
        return results

    def candidates(self, observations, map_from_camera):
        """返回所有与最佳解误差接近的圆框位姿，交由多视角模块消歧。"""
        results = []
        for observation in observations:
            results.extend(self._observation_candidates(observation, map_from_camera))
        results.sort(key=lambda item: item[2])
        unique = []
        for center, yaw, error in results:
            duplicate = next((index for index, item in enumerate(unique)
                              if np.linalg.norm(center - item[0]) < 0.05
                              and plane_angle(yaw, item[1]) < math.radians(4.0)), None)
            if duplicate is None:
                unique.append((center, yaw, error))
            elif error < unique[duplicate][2]:
                unique[duplicate] = (center, yaw, error)
        if not unique:
            return []
        best_error = min(item[2] for item in unique)
        return [item for item in unique
                if item[2] <= best_error + self.cfg['ambiguity_error_margin']][
                    :self.cfg['max_pose_candidates']
                ]
