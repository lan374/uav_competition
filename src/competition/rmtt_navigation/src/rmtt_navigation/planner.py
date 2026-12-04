"""PythonRobotics A* 适配器与连续碰撞复核。"""

import contextlib
import importlib.util
import io
import math
import os

import numpy as np
import rospkg

from .geometry import point_segment_distance


def segment_distance(first_start, first_end, second_start, second_end):
    """计算二维线段之间的最短距离。"""
    first_start, first_end, second_start, second_end = (
        np.asarray(value, dtype=float)
        for value in (first_start, first_end, second_start, second_end)
    )

    def cross(first, second):
        return first[0] * second[1] - first[1] * second[0]

    first_vector = first_end - first_start
    second_vector = second_end - second_start
    denominator = cross(first_vector, second_vector)
    if abs(denominator) > 1e-10:
        first_ratio = cross(second_start - first_start, second_vector) / denominator
        second_ratio = cross(second_start - first_start, first_vector) / denominator
        if 0.0 <= first_ratio <= 1.0 and 0.0 <= second_ratio <= 1.0:
            return 0.0

    return min(
        point_segment_distance(first_start, second_start, second_end),
        point_segment_distance(first_end, second_start, second_end),
        point_segment_distance(second_start, first_start, first_end),
        point_segment_distance(second_end, first_start, first_end),
    )


class Planner:
    """调用 PythonRobotics A*，并对输出路径做工程约束检查。"""

    def __init__(self, bounds, resolution, obstacles, safety_margin, walls=(),
                 algorithm='python_robotics_astar', python_robotics_root='',
                 allow_diagonal_motion=False):
        self.bounds = tuple(float(value) for value in bounds)
        self.resolution = float(resolution)
        self.safety_margin = float(safety_margin)
        self.obstacles = list(obstacles)
        self.walls = list(walls)
        self.algorithm = algorithm
        self.allow_diagonal_motion = allow_diagonal_motion
        self.python_robotics_root = python_robotics_root or self._default_python_robotics_root()
        self._validate_configuration()
        self.astar_module = self._load_python_robotics_astar()

    @staticmethod
    def _default_python_robotics_root():
        navigation_path = rospkg.RosPack().get_path('rmtt_navigation')
        return os.path.abspath(os.path.join(navigation_path, '..', '..', '..', 'third_party', 'PythonRobotics'))

    def _validate_configuration(self):
        x_min, x_max, y_min, y_max = self.bounds
        if not np.all(np.isfinite(self.bounds)) or not (x_min < x_max and y_min < y_max):
            raise ValueError('Invalid map bounds')
        if not math.isfinite(self.resolution) or self.resolution <= 0.0:
            raise ValueError('Grid resolution must be positive')
        if not math.isfinite(self.safety_margin) or self.safety_margin < 0.0:
            raise ValueError('Invalid safety inflation radius')
        if self.algorithm != 'python_robotics_astar':
            raise ValueError('Only planner/algorithm=python_robotics_astar is supported')
        if not isinstance(self.allow_diagonal_motion, bool):
            raise ValueError('planner/allow_diagonal_motion must be a boolean')
        for obstacle in self.obstacles:
            values = [obstacle['x'], obstacle['y'], obstacle['radius']]
            if not np.all(np.isfinite(values)) or obstacle['radius'] < 0.0:
                raise ValueError('Invalid obstacle parameters')

    def _load_python_robotics_astar(self):
        source_file = os.path.join(
            self.python_robotics_root, 'PathPlanning', 'AStar', 'a_star.py'
        )
        if not os.path.isfile(source_file):
            raise ValueError('PythonRobotics A* source not found: ' + source_file)
        # 上游示例即使关闭动画也会在模块加载时导入 pyplot。
        # 仿真容器没有桌面和 tkinter，因此在导入前强制选择无界面后端。
        os.environ['MPLBACKEND'] = 'Agg'
        specification = importlib.util.spec_from_file_location(
            'rmtt_python_robotics_astar', source_file
        )
        module = importlib.util.module_from_spec(specification)
        specification.loader.exec_module(module)
        module.show_animation = False
        return module

    def inside(self, point, extra_margin=0.0):
        """检查无人机包络膨胀后是否仍位于地图边界内。"""
        x_position, y_position = point
        x_min, x_max, y_min, y_max = self.bounds
        margin = self.safety_margin + extra_margin
        return (
            np.all(np.isfinite(point))
            and x_min + margin <= x_position <= x_max - margin
            and y_min + margin <= y_position <= y_max - margin
        )

    def clear(self, start, end):
        """连续检查整条线段，不只检查离散路径点。"""
        if not self.inside(start) or not self.inside(end):
            return False
        return self.obstacle_clear(start, end)

    def obstacle_clear(self, start, end):
        """检查真实障碍；定位毯外的进入段不受毯边界限制。"""
        if not np.all(np.isfinite([start, end])):
            return False
        for obstacle in self.obstacles:
            center = [obstacle['x'], obstacle['y']]
            if point_segment_distance(center, start, end) <= (
                    obstacle['radius'] + self.safety_margin):
                return False
        for wall in self.walls:
            if segment_distance(start, end, wall['a'], wall['b']) <= (
                    wall['radius'] + self.safety_margin):
                return False
        return True

    def entry_point(self, start):
        """从毯外选择最近的、可直线进入且避开障碍的毯内点。"""
        start = np.asarray(start, dtype=float)
        if not self.obstacle_clear(start, start):
            raise ValueError('Entry pose lies in an inflated obstacle: ' + str(start))
        if self.inside(start, 2.0 * self.resolution):
            return tuple(start)
        x_min, x_max, y_min, y_max = self.bounds
        inset = self.safety_margin + 2.0 * self.resolution
        left, right = x_min + inset, x_max - inset
        bottom, top = y_min + inset, y_max - inset
        if left >= right or bottom >= top:
            raise ValueError('No interior entry area in map')
        candidates = [(float(np.clip(start[0], left, right)),
                       float(np.clip(start[1], bottom, top)))]
        for x in np.linspace(left, right, int(math.ceil((right - left) / self.resolution)) + 1):
            candidates.extend([(x, bottom), (x, top)])
        for y in np.linspace(bottom, top, int(math.ceil((top - bottom) / self.resolution)) + 1):
            candidates.extend([(left, y), (right, y)])
        for point in sorted(candidates, key=lambda p: math.dist(start, p)):
            if self.obstacle_clear(start, point):
                return tuple(point)
        raise ValueError('No obstacle-free carpet entry from ' + str(start))

    def _append_filled_circle(self, x_points, y_points, center, radius):
        """把有尺寸的障碍物离散成点云，交给仅接受点障碍的 A*。"""
        sampling_step = self.resolution / 2.0
        x_min, x_max, y_min, y_max = self.bounds

        def append_if_inside(x_position, y_position):
            # 场外障碍物不能改变上游 A* 的栅格范围。
            if x_min <= x_position <= x_max and y_min <= y_position <= y_max:
                x_points.append(float(x_position))
                y_points.append(float(y_position))

        # 无论半径是否小于采样步长，都必须保留圆心；否则细墙会生成空点集。
        append_if_inside(center[0], center[1])
        if radius <= 0.0:
            return
        # 点障碍之间仍有 sampling_step 级间隙。给 A* 点云增加半个采样步长
        # 的保守护栏，连续复核仍使用真实 radius，不会改变最终安全定义。
        sampled_radius = radius + sampling_step
        for offset_x, offset_y in ((sampled_radius, 0.0), (-sampled_radius, 0.0),
                                   (0.0, sampled_radius), (0.0, -sampled_radius)):
            append_if_inside(center[0] + offset_x, center[1] + offset_y)
        x_values = np.arange(center[0] - sampled_radius,
                             center[0] + sampled_radius + sampling_step,
                             sampling_step)
        y_values = np.arange(center[1] - sampled_radius,
                             center[1] + sampled_radius + sampling_step,
                             sampling_step)
        for x_position in x_values:
            for y_position in y_values:
                if math.hypot(x_position - center[0],
                              y_position - center[1]) <= sampled_radius:
                    append_if_inside(x_position, y_position)

    def _python_robotics_obstacle_points(self):
        """构造 PythonRobotics A* 所需的 ox、oy 点列表。"""
        x_min, x_max, y_min, y_max = self.bounds
        sampling_step = self.resolution / 2.0
        x_points, y_points = [], []

        # 地图边界作为封闭障碍线，阻止 A* 走出定位区域。
        for x_position in np.arange(x_min, x_max + sampling_step, sampling_step):
            x_points.extend([float(x_position), float(x_position)])
            y_points.extend([y_min, y_max])
        for y_position in np.arange(y_min, y_max + sampling_step, sampling_step):
            x_points.extend([x_min, x_max])
            y_points.extend([float(y_position), float(y_position)])

        # 外侧哨兵点只用于稳定上游实现的取整地图范围。
        x_points.extend([math.floor(x_min), math.ceil(x_max)])
        y_points.extend([math.floor(y_min), math.ceil(y_max)])

        for obstacle in self.obstacles:
            self._append_filled_circle(
                x_points, y_points,
                [obstacle['x'], obstacle['y']], obstacle['radius']
            )

        for wall in self.walls:
            wall_start = np.asarray(wall['a'], dtype=float)
            wall_end = np.asarray(wall['b'], dtype=float)
            wall_length = np.linalg.norm(wall_end - wall_start)
            sample_count = max(2, int(math.ceil(wall_length / sampling_step)) + 1)
            for ratio in np.linspace(0.0, 1.0, sample_count):
                center = wall_start + ratio * (wall_end - wall_start)
                self._append_filled_circle(
                    x_points, y_points, center, wall['radius']
                )

        return x_points, y_points

    def _populate_exact_obstacle_map(self, upstream_planner):
        """直接按连续几何填充 A* 栅格，避免上游逐点云扫描的高开销。"""
        # 四邻域边长为 resolution；增加半格护栏后，只要相邻栅格点可用，
        # 它们之间的整条边就不会越过真实安全包络。
        grid_guard = self.resolution / 2.0
        inflated_margin = self.safety_margin + grid_guard
        x_min, x_max, y_min, y_max = self.bounds
        obstacle_map = []
        for x_index in range(upstream_planner.x_width):
            x_position = upstream_planner.calc_grid_position(
                x_index, upstream_planner.min_x
            )
            column = []
            for y_index in range(upstream_planner.y_width):
                y_position = upstream_planner.calc_grid_position(
                    y_index, upstream_planner.min_y
                )
                blocked = not (
                    x_min + inflated_margin <= x_position <= x_max - inflated_margin
                    and y_min + inflated_margin <= y_position <= y_max - inflated_margin
                )
                if not blocked:
                    for obstacle in self.obstacles:
                        if math.hypot(
                                x_position - obstacle['x'],
                                y_position - obstacle['y']) <= (
                                    obstacle['radius'] + inflated_margin):
                            blocked = True
                            break
                if not blocked:
                    point = (x_position, y_position)
                    for wall in self.walls:
                        if point_segment_distance(point, wall['a'], wall['b']) <= (
                                wall['radius'] + inflated_margin):
                            blocked = True
                            break
                column.append(blocked)
            obstacle_map.append(column)
        upstream_planner.obstacle_map = obstacle_map

    def _shortcut_path(self, path):
        """只在整条捷径通过连续碰撞检查时删除中间点。"""
        simplified = [path[0]]
        start_index = 0
        while start_index < len(path) - 1:
            end_index = len(path) - 1
            while end_index > start_index + 1 and not self.clear(
                    path[start_index], path[end_index]):
                end_index -= 1
            simplified.append(path[end_index])
            start_index = end_index
        return simplified

    def plan(self, start, goal):
        """返回从 start 到 goal 的连续安全二维路径。"""
        start = tuple(float(value) for value in start)
        goal = tuple(float(value) for value in goal)
        if not self.clear(start, start) or not self.clear(goal, goal):
            raise ValueError('Start or goal conflicts with map bounds or obstacles')
        if self.clear(start, goal):
            return [start, goal]

        # 只用四角确定 PythonRobotics 的地图尺寸；其默认点云碰撞图随后会被
        # 连续几何占用图替换，避免 O(栅格数×点云数) 的长时间阻塞。
        x_min, x_max, y_min, y_max = self.bounds
        obstacle_x = [math.floor(x_min), math.ceil(x_max),
                      math.floor(x_min), math.ceil(x_max)]
        obstacle_y = [math.floor(y_min), math.floor(y_min),
                      math.ceil(y_max), math.ceil(y_max)]
        # 上游示例会直接向 stdout 打印栅格尺寸和 Find goal；任务监视器已有
        # 统一状态输出，因此在此屏蔽这些无法结构化的调试文本。
        with contextlib.redirect_stdout(io.StringIO()):
            upstream_planner = self.astar_module.AStarPlanner(
                obstacle_x, obstacle_y, self.resolution, 0.0
            )
        self._populate_exact_obstacle_map(upstream_planner)
        if not self.allow_diagonal_motion:
            # 上游八邻域会从膨胀障碍物的栅格角点斜穿；连续复核会正确拒绝，
            # 但这会导致已经“找到”的路径整体中止。四邻域从源头禁止切角。
            upstream_planner.motion = [
                motion for motion in upstream_planner.motion
                if motion[0] == 0 or motion[1] == 0
            ]
        with contextlib.redirect_stdout(io.StringIO()):
            path_x, path_y = upstream_planner.planning(
                start[0], start[1], goal[0], goal[1]
            )
        path = list(zip(reversed(path_x), reversed(path_y)))

        if len(path) < 2:
            raise ValueError('PythonRobotics A* could not find a path')
        if math.dist(path[0], start) > 2.0 * self.resolution:
            raise ValueError('PythonRobotics A* path does not connect to the start')
        if math.dist(path[-1], goal) > 2.0 * self.resolution:
            raise ValueError('PythonRobotics A* path does not connect to the goal')

        path[0] = start
        path[-1] = goal
        for first, second in zip(path[:-1], path[1:]):
            if not self.clear(first, second):
                raise ValueError(
                    'PythonRobotics A* path segment failed continuous collision checking: '
                    + str(first) + ' -> ' + str(second)
                )
        return self._shortcut_path(path)
