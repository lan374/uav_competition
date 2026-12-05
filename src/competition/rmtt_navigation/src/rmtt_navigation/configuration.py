"""Navigation defaults shared by the single real configuration and legacy launches."""
import copy

NAVIGATION_DEFAULTS = {'loop': {'control_rate_hz': 20.0},
 'planner': {'algorithm': 'python_robotics_astar',
             'allow_diagonal_motion': False,
             'radar_clearance_m': 0.0,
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


# Fixed competition geometry and the current real-aircraft navigation defaults.
# Both the mission and navigation nodes use this profile when loading the compact YAML.
COMPETITION_DEFAULTS = {'frames': {'map_frame': 'map'},
 'map': {'bounds': {'x_min_m': -1.5, 'x_max_m': 1.5, 'y_min_m': -1.5, 'y_max_m': 1.5},
         'grid_resolution_m': 0.025,
         'obstacles': [{'name': 'radar_1', 'x_m': -0.3, 'y_m': -0.45, 'radius_m': 0.5},
                       {'name': 'radar_2', 'x_m': 0.35, 'y_m': 0.55, 'radius_m': 0.5}]},
 'navigation': {'loop': {'control_rate_hz': 20.0},
                'planner': {'algorithm': 'python_robotics_astar',
                            'allow_diagonal_motion': False,
                            'radar_clearance_m': 0.0,
                            'python_robotics_root': ''},
                'controller': {'planar': True,
                               'proportional_gain': {'horizontal': 0.7,
                                                     'vertical': 0.6,
                                                     'yaw': 1.0},
                               'command_limit': {'linear_xy': 0.15,
                                                 'navigation_linear_xy': 0.25,
                                                 'linear_z': 0.12,
                                                 'angular_z': 0.35},
                               'arrival_tolerance': {'horizontal_position_m': 0.15,
                                                     'vertical_position_m': 0.12,
                                                     'yaw_rad': 0.1,
                                                     'settle_time_s': 0.2},
                               'lookahead_m': 0.15},
                'safety': {'pose_timeout_s': 0.8, 'command_timeout_s': 0.8,
                           'max_path_deviation_m': 0.04}},
 'flight': {'vehicle_radius_m': 0.1, 'safety_clearance_m': 0.0}}


def competition_settings(overrides):
    return merge(COMPETITION_DEFAULTS, overrides)
