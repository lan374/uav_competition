"""Pure mission geometry and configuration validation (SI units)."""
import math
import numpy as np


def wrap(value):
    return (value + math.pi) % (2*math.pi) - math.pi


def rotation(q):
    q = np.asarray(q, float)
    norm = np.linalg.norm(q)
    if not np.isfinite(q).all() or norm < 1e-8:
        raise ValueError('Invalid pose quaternion')
    x,y,z,w = q / norm
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def mount(pitch_deg, yaw_deg):
    p,y = math.radians(pitch_deg), math.radians(yaw_deg)
    rz=np.array([[math.cos(y),-math.sin(y),0],[math.sin(y),math.cos(y),0],[0,0,1]])
    ry=np.array([[math.cos(p),0,math.sin(p)],[0,1,0],[-math.sin(p),0,math.cos(p)]])
    optical=np.array([[0,0,1],[-1,0,0],[0,-1,0]])
    return rz @ ry @ optical


def fuse_ring(camera_position, camera_normal, body_position, body_rotation, cfg):
    camera = cfg['camera']
    transform = mount(camera['pitch_deg'], camera['yaw_deg'])
    position = np.asarray(body_position) + body_rotation @ (
        np.asarray(camera['translation_body_m']) + transform @ camera_position)
    normal = body_rotation @ transform @ camera_normal
    yaw = math.atan2(normal[1],normal[0]) - math.radians(camera['qr_plane_yaw_offset_deg'])
    direction=np.array([math.cos(yaw),math.sin(yaw),0])
    if np.dot(direction, position-np.asarray(body_position)) < 0:
        yaw=wrap(yaw+math.pi)
    if abs(position[2]-cfg['ring']['center_height_m']) > cfg['acquisition']['height_error_m']:
        raise ValueError('Ring estimate disagrees with configured ring height')
    position[2] = cfg['ring']['center_height_m']
    return position, yaw


def validate(cfg):
    def finite(value):
        if isinstance(value, dict):
            return all(finite(v) for v in value.values())
        if isinstance(value, list):
            return all(finite(v) for v in value)
        return not isinstance(value, (int,float)) or math.isfinite(value)
    if not finite(cfg):
        raise ValueError('Configuration contains NaN or infinity')
    if not cfg['parameters_confirmed'] or not cfg['localization']['convention_confirmed']:
        raise ValueError('Fill and confirm map/landing parameters and localization conventions')
    bounds = cfg['map']
    if not all(a < b for a,b in zip(bounds['min_xyz_m'],bounds['max_xyz_m'])):
        raise ValueError('Flight bounds must have positive extent')
    if len(bounds['min_xyz_m']) != 3 or len(bounds['max_xyz_m']) != 3:
        raise ValueError('Flight bounds require xyz')
    ring, flight = cfg['ring'],cfg['flight']
    if min(ring['inner_diameter_m'],ring['center_height_m'],ring['before_distance_m'],
           ring['after_distance_m'],flight['takeoff_height_m'],cfg['landing']['hover_height_m']) <= 0:
        raise ValueError('Fill positive heights, ring size and waypoint offsets')
    if ring['inner_diameter_m']/2 <= flight['drone_radius_m']+flight['clearance_m']:
        raise ValueError('No usable aperture clearance')
    for section, keys in [('control',['kp_position','kp_yaw','max_speed_mps','max_yaw_rate_rps',
                                      'acceleration_mps2','position_tolerance_m','yaw_tolerance_deg','dwell_s']),
                          ('localization',['timeout_s','position_scale_m','image_pose_skew_s']),
                          ('acquisition',['samples','position_std_m','yaw_std_deg','height_error_m']),
                          ('planning',['spacing_m','timeout_s']),
                          ('detection',['max_age_s','qr_min_side_px','qr_max_reprojection_error_px'])]:
        if any(cfg[section][key] <= 0 for key in keys):
            raise ValueError('Non-positive setting in '+section)
    if len(cfg['camera']['translation_body_m']) != 3:
        raise ValueError('Camera body offset requires xyz')
    return True


def body_velocity(position, yaw, target, cfg):
    error=np.asarray(target[:3])-np.asarray(position)
    velocity=cfg['kp_position']*error
    norm=np.linalg.norm(velocity)
    if norm > cfg['max_speed_mps']:
        velocity *= cfg['max_speed_mps']/norm
    c,s=math.cos(yaw),math.sin(yaw)
    body=np.array([c*velocity[0]+s*velocity[1],-s*velocity[0]+c*velocity[1],velocity[2]])
    angular=max(-cfg['max_yaw_rate_rps'],min(cfg['max_yaw_rate_rps'],cfg['kp_yaw']*wrap(target[3]-yaw)))
    return body, angular
