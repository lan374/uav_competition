"""Navigation defaults shared by the single real configuration and legacy launches."""
import copy

NAVIGATION_DEFAULTS = {'loop': {'control_rate_hz': 20.0},
 'planner': {'algorithm': 'python_robotics_astar',
             'allow_diagonal_motion': False,
             'python_robotics_root': ''},
 'controller': {'proportional_gain': {'horizontal': 0.7,
                                      'vertical': 0.6,
                                      'yaw': 1.0},
                'command_limit': {'linear_xy': 0.15,
                                  'linear_z': 0.12,
                                  'angular_z': 0.35},
                'arrival_tolerance': {'horizontal_position_m': 0.025,
                                      'vertical_position_m': 0.03,
                                      'yaw_rad': 0.08,
                                      'settle_time_s': 0.6}},
 'safety': {'pose_timeout_s': 0.4, 'max_path_deviation_m': 0.04}}


def merge(base, overrides):
    result = copy.deepcopy(base)
    for key, value in overrides.items():
        if isinstance(value, dict) and isinstance(result.get(key), dict):
            result[key] = merge(result[key], value)
        else:
            result[key] = copy.deepcopy(value)
    return result


def navigation_settings(overrides, map_frame):
    result = merge(NAVIGATION_DEFAULTS, overrides)
    result['frames'] = {'map_frame': map_frame}
    return result
