from pathlib import Path
import textwrap

ROOT = Path('/tmp/ring_stack/packages')


def put(package, name, text):
    path = ROOT / package / name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(textwrap.dedent(text).lstrip('\n'))


def package(name, module, deps):
    put(name, 'package.xml', f'''<package format="2">
  <name>{name}</name><version>0.1.0</version>
  <description>Real-drone ring mission: {name}.</description>
  <maintainer email="yl@localhost">yl</maintainer><license>BSD-3-Clause</license>
  <buildtool_depend>catkin</buildtool_depend>
  {''.join('<depend>' + d + '</depend>' for d in deps)}
  <test_depend>python3-nose</test_depend>
</package>
''')
    put(name, 'CMakeLists.txt', f'''cmake_minimum_required(VERSION 3.0.2)
project({name})
find_package(catkin REQUIRED COMPONENTS {' '.join(d for d in deps if not d.startswith('python3-'))})
catkin_python_setup()
catkin_package()
catkin_install_python(PROGRAMS scripts/{name}_node.py
  DESTINATION ${{CATKIN_PACKAGE_BIN_DESTINATION}})
install(DIRECTORY launch/ DESTINATION ${{CATKIN_PACKAGE_SHARE_DESTINATION}}/launch)
''')
    put(name, 'setup.py', f'''from setuptools import setup
from catkin_pkg.python_setup import generate_distutils_setup
setup(**generate_distutils_setup(packages=['{module}'], package_dir={{'': 'src'}}))
''')
    put(name, f'src/{module}/__init__.py', '')


package('detection', 'ring_detection', ['rospy', 'geometry_msgs', 'sensor_msgs', 'cv_bridge', 'python3-numpy', 'python3-opencv'])
package('route_planner', 'ring_routes', ['rospy', 'geometry_msgs', 'nav_msgs'])
package('mission_control', 'ring_mission', ['rospy', 'geometry_msgs', 'sensor_msgs', 'std_msgs', 'std_srvs', 'nav_msgs', 'python3-numpy'])

# Extract the already tested perception math without importing the old controller.
old = Path('/home/yl/my_project/tt_ws/src/rmtt_ros/rmtt_tracker/scripts/rmtt_circle_tracker.py').read_text()
vision = old[old.index('def find_circle('):old.index('def circle_ray(')]
vision = vision.replace('candidates.append((error, yaw))', 'candidates.append((error, yaw, rotation[:, 2].copy()))')
vision = vision.replace('candidates.sort()', 'candidates.sort(key=lambda item: item[0])')
vision = vision.replace('error, yaw = candidates[0]', 'error, yaw, normal = candidates[0]')
vision = vision.replace('other_error, other_yaw = candidates[1]', 'other_error, other_yaw, _ = candidates[1]')
vision = vision.replace('    return yaw, error', '    if normal[2] < 0:\n        normal = -normal\n    return yaw, error, normal')
vision = vision.replace("'corners': matches[0]}", "'corners': matches[0], 'normal': result[2]}")
put('detection', 'src/ring_detection/vision.py', '"""QR and circle geometry, extracted from the tested circle tracker."""\nimport math\nimport cv2\nimport numpy as np\n\n' + vision)

put('detection', 'scripts/detection_node.py', '''
#!/usr/bin/env python3
"""Publish observations only. Never publish flight commands."""
import copy
import math
import threading
import time
import cv2
import numpy as np
import rospy
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PoseStamped, QuaternionStamped
from sensor_msgs.msg import Image, CameraInfo
from ring_detection.vision import detect_qr_pose, find_circle


def normal_quaternion(normal):
    normal = np.asarray(normal, float)
    normal /= np.linalg.norm(normal)
    q = np.array([-normal[1], normal[0], 0., 1. + normal[2]])
    return q / np.linalg.norm(q)


class Detection:
    def __init__(self):
        self.cfg = rospy.get_param('/ring_mission')
        self.options = self.cfg['detection']
        self.bridge = CvBridge()
        self.detector = cv2.QRCodeDetector()
        self.lock = threading.Lock()
        self.image = self.info = None
        self.last = None
        topics = self.cfg['topics']
        self.pose_pub = rospy.Publisher(topics['ring_camera'], PoseStamped, queue_size=1)
        self.normal_pub = rospy.Publisher(topics['plane_camera'], QuaternionStamped, queue_size=1)
        rospy.Subscriber(topics['image'], Image, self.image_cb, queue_size=1, buff_size=2**24)
        rospy.Subscriber(topics['camera_info'], CameraInfo, self.info_cb, queue_size=1)

    def image_cb(self, msg):
        with self.lock:
            self.image = msg

    def info_cb(self, msg):
        if (msg.width <= 0 or msg.height <= 0 or msg.K[0] <= 0 or msg.K[4] <= 0
                or not np.isfinite(list(msg.K) + list(msg.D)).all()
                or msg.distortion_model not in ('', 'plumb_bob', 'rational_polynomial')
                or len(msg.D) not in (0, 4, 5, 8, 12, 14)):
            rospy.logwarn_throttle(5, 'Invalid camera calibration')
            with self.lock:
                self.info = None
            return
        with self.lock:
            self.info = msg

    def process(self):
        with self.lock:
            msg, info = self.image, self.info
        if msg is None or info is None or msg is self.last:
            return
        self.last = msg
        age = (rospy.Time.now() - msg.header.stamp).to_sec()
        expected = self.cfg['camera']['frame_id'].strip('/')
        if (msg.header.stamp.is_zero() or not -0.05 <= age <= self.options['max_age_s']
                or msg.header.frame_id.strip('/') != expected):
            rospy.logwarn_throttle(5, 'Reject image: stale timestamp or unexpected optical frame')
            return
        try:
            image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            qr = detect_qr_pose(self.detector, image, info, self.options['qr_content'],
                                0., 0., self.options['qr_min_side_px'],
                                self.options['qr_max_reprojection_error_px'])
            if qr is None:
                return
            q = normal_quaternion(qr['normal'])
            normal_msg = QuaternionStamped(header=copy.deepcopy(msg.header))
            (normal_msg.quaternion.x, normal_msg.quaternion.y,
             normal_msg.quaternion.z, normal_msg.quaternion.w) = q
            # Publish a bearing-independent plane orientation even if no circle exists.
            if (rospy.Time.now() - msg.header.stamp).to_sec() > self.options['max_age_s']:
                return
            self.normal_pub.publish(normal_msg)
            obliquity = math.degrees(math.acos(float(np.clip(qr['normal'][2], -1, 1))))
            if obliquity > self.options['max_range_obliquity_deg']:
                return  # Apparent-circle size is only used approximately head-on.
            width, height = self.options['width'], self.options['height']
            small = cv2.resize(image, (width, height))
            center = np.mean(qr['corners'], axis=0)
            center = (center[0] * width / image.shape[1], center[1] * height / image.shape[0])
            circle = find_circle(small, self.options['min_radius_px'],
                                 self.options['max_radius_px'], self.options['hough_threshold'], center)
            if circle is None:
                return
            matrix = np.array(info.K, float).reshape(3, 3)
            matrix[0, :] *= width / info.width
            matrix[1, :] *= height / info.height
            distortion = np.array(info.D, float)
            distortion = distortion if distortion.size else None
            x, y, radius = circle
            # Undistort the center and opposite rim samples before using diameter.
            points = np.array([[[x,y]], [[x-radius,y]], [[x+radius,y]],
                               [[x,y-radius]], [[x,y+radius]]], np.float64)
            points = cv2.undistortPoints(points, matrix, distortion).reshape(-1, 2)
            diameter = (np.linalg.norm(points[2]-points[1]) +
                        np.linalg.norm(points[4]-points[3])) / 2
            if diameter <= 0:
                return
            depth = self.cfg['ring']['inner_diameter_m'] / diameter
            if not self.options['min_range_m'] <= depth <= self.options['max_range_m']:
                return
            if (rospy.Time.now() - msg.header.stamp).to_sec() > self.options['max_age_s']:
                return
            pose = PoseStamped(header=copy.deepcopy(msg.header))
            pose.pose.position.x = float(points[0, 0] * depth)
            pose.pose.position.y = float(points[0, 1] * depth)
            pose.pose.position.z = float(depth)
            pose.pose.orientation = normal_msg.quaternion
            self.pose_pub.publish(pose)
        except (CvBridgeError, cv2.error, ValueError) as error:
            rospy.logwarn_throttle(5, 'Detection rejected: %s', error)

    def run(self):
        while not rospy.is_shutdown():
            self.process()
            time.sleep(0.03)


if __name__ == '__main__':
    rospy.init_node('ring_detection')
    Detection().run()
''')

put('route_planner', 'src/ring_routes/geometry.py', '''
"""Sparse straight-line ring route; no spline across the aperture."""
import math


def waypoints(center, yaw, before, after, landing):
    if before <= 0 or after <= 0:
        raise ValueError('Ring offsets must be positive')
    x, y, z = center
    nx, ny = math.cos(yaw), math.sin(yaw)
    return [(x-before*nx, y-before*ny, z, yaw), (x,y,z,yaw),
            (x+after*nx, y+after*ny, z, yaw), tuple(landing)]


def sample_route(points, spacing):
    if spacing <= 0:
        raise ValueError('Path spacing must be positive')
    result = [points[0]]
    for start, end in zip(points, points[1:]):
        steps = max(1, int(math.ceil(math.dist(start[:3], end[:3]) / spacing)))
        for step in range(1, steps + 1):
            ratio = step / steps
            xyz = tuple(start[i] + ratio * (end[i]-start[i]) for i in range(3))
            # Yaw is interpolated on the shortest angular arc.
            delta = (end[3]-start[3]+math.pi) % (2*math.pi)-math.pi
            result.append(xyz + (start[3]+ratio*delta,))
    return result


def inside(point, bounds):
    return all(low <= value <= high for value, low, high in
               zip(point[:3], bounds['min_xyz_m'], bounds['max_xyz_m']))
''')

put('route_planner', 'scripts/route_planner_node.py', '''
#!/usr/bin/env python3
import math
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from ring_routes.geometry import waypoints, sample_route, inside


def yaw_of(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class Planner:
    def __init__(self):
        self.cfg = rospy.get_param('/ring_mission')
        topics = self.cfg['topics']
        self.waypoint_pub = rospy.Publisher(topics['waypoints'], Path, queue_size=1, latch=True)
        self.path_pub = rospy.Publisher(topics['path'], Path, queue_size=1, latch=True)
        rospy.Subscriber(topics['ring_map'], PoseStamped, self.callback, queue_size=1)

    def path(self, values, header):
        path = Path(header=header)
        for x,y,z,yaw in values:
            pose = PoseStamped(header=header)
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = x,y,z
            pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
            path.poses.append(pose)
        return path

    def callback(self, msg):
        if msg.header.frame_id != self.cfg['map']['frame_id']:
            return
        p = msg.pose.position
        ring, landing = self.cfg['ring'], self.cfg['landing']
        values = waypoints((p.x,p.y,p.z), yaw_of(msg.pose.orientation),
                           ring['before_distance_m'], ring['after_distance_m'],
                           (landing['x_m'], landing['y_m'], landing['hover_height_m'],
                            math.radians(landing['yaw_deg'])))
        if not all(inside(point, self.cfg['map']) for point in values):
            rospy.logerr('Route rejected: waypoint outside configured flight bounds')
            return
        # Preserve ring-estimate stamp as a plan identity; never stamp an old plan as new.
        self.waypoint_pub.publish(self.path(values, msg.header))
        self.path_pub.publish(self.path(sample_route(values, self.cfg['planning']['spacing_m']), msg.header))


if __name__ == '__main__':
    rospy.init_node('ring_route_planner')
    Planner()
    rospy.spin()
''')

put('mission_control', 'src/ring_mission/core.py', '''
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
''')

put('mission_control', 'scripts/mission_control_node.py', '''
#!/usr/bin/env python3
"""Single command owner. Launching does not take off; call the start service."""
import copy
import math
import threading
import time
from collections import deque
import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped, QuaternionStamped, Twist
from nav_msgs.msg import Path
from sensor_msgs.msg import Range
from std_msgs.msg import Empty, String, UInt8
from std_srvs.srv import Trigger, TriggerResponse
from ring_mission.core import rotation, mount, fuse_ring, validate, body_velocity, wrap


def qvalues(q):
    return [q.x,q.y,q.z,q.w]


def xyz(p):
    return np.array([p.x,p.y,p.z], float)


class Mission:
    def __init__(self):
        self.cfg=rospy.get_param('/ring_mission')
        self.lock=threading.RLock()
        self.state='IDLE'
        self.state_at=time.monotonic()
        self.pose=None
        self.pose_at=0.
        self.pad_id=None
        self.pad_at=0.
        self.history=deque(maxlen=200)
        self.samples=deque(maxlen=self.cfg['acquisition']['samples'])
        self.normal=None
        self.normal_at=0.
        self.route=None
        self.plan_stamp=None
        self.hold=None
        self.goal=None
        self.arrived_at=None
        self.last_velocity=np.zeros(3)
        self.landing_sent=False
        self.range=None
        self.range_at=0.
        self.start_stamp=rospy.Time(0)
        topics=self.cfg['topics']
        self.cmd_pub=rospy.Publisher(topics['cmd_vel'],Twist,queue_size=1)
        self.takeoff_pub=rospy.Publisher(topics['takeoff'],Empty,queue_size=1)
        self.land_pub=rospy.Publisher(topics['land'],Empty,queue_size=1)
        self.state_pub=rospy.Publisher(topics['state'],String,queue_size=1,latch=True)
        self.ring_pub=rospy.Publisher(topics['ring_map'],PoseStamped,queue_size=1,latch=True)
        self.goal_pub=rospy.Publisher(topics['target'],PoseStamped,queue_size=1)
        rospy.Subscriber(topics['pose'],PoseStamped,self.pose_cb,queue_size=10)
        rospy.Subscriber(topics['pad_id'],UInt8,self.pad_cb,queue_size=1)
        rospy.Subscriber(topics['tof'],Range,self.range_cb,queue_size=1)
        rospy.Subscriber(topics['plane_camera'],QuaternionStamped,self.normal_cb,queue_size=1)
        rospy.Subscriber(topics['ring_camera'],PoseStamped,self.ring_cb,queue_size=1)
        rospy.Subscriber(topics['waypoints'],Path,self.route_cb,queue_size=1)
        rospy.Service('~start',Trigger,self.start)
        rospy.Service('~stop',Trigger,self.stop)
        rospy.Service('~land',Trigger,self.land)
        self.state_pub.publish(String(data=self.state))

    def state_to(self,state):
        self.state=state
        self.state_at=time.monotonic()
        self.arrived_at=None
        self.state_pub.publish(String(data=state))
        rospy.loginfo('Ring mission: %s',state)

    def pose_cb(self,msg):
        try:
            if msg.header.frame_id != self.cfg['localization']['input_frame_id']:
                return
            age=(rospy.Time.now()-msg.header.stamp).to_sec()
            if msg.header.stamp.is_zero() or not -0.05 <= age <= self.cfg['localization']['timeout_s']:
                return
            r=rotation(qvalues(msg.pose.orientation))
            p=xyz(msg.pose.position)*self.cfg['localization']['position_scale_m']
            if not np.isfinite(p).all():
                return
            yaw=math.atan2(r[1,0],r[0,0])
            with self.lock:
                self.pose=(p,r,yaw)
                self.pose_at=time.monotonic()
                self.history.append((msg.header.stamp.to_sec(),p,r))
        except ValueError:
            return

    def pad_cb(self,msg):
        with self.lock:
            self.pad_id=msg.data
            self.pad_at=time.monotonic()

    def range_cb(self,msg):
        with self.lock:
            if math.isfinite(msg.range) and msg.min_range <= msg.range <= msg.max_range:
                self.range=msg.range
                self.range_at=time.monotonic()

    def localized(self):
        timeout=self.cfg['localization']['timeout_s']
        now=time.monotonic()
        return (self.pose is not None and now-self.pose_at < timeout and
                self.pad_id==self.cfg['localization']['expected_pad_id'] and now-self.pad_at < timeout)

    def observation_pose(self,msg):
        if (not self.localized() or msg.header.frame_id.strip('/') != self.cfg['camera']['frame_id'].strip('/')
                or msg.header.stamp.is_zero()):
            return None
        age=(rospy.Time.now()-msg.header.stamp).to_sec()
        if not -0.05 <= age <= self.cfg['detection']['max_age_s'] or not self.history:
            return None
        matched=min(self.history,key=lambda item:abs(item[0]-msg.header.stamp.to_sec()))
        if abs(matched[0]-msg.header.stamp.to_sec()) > self.cfg['localization']['image_pose_skew_s']:
            return None
        return matched[1],matched[2]

    def normal_cb(self,msg):
        with self.lock:
            if self.state!='SEARCH':
                return
            matched=self.observation_pose(msg)
            if matched is None:
                return
            try:
                cam=self.cfg['camera']
                normal=matched[1] @ mount(cam['pitch_deg'],cam['yaw_deg']) @ rotation(qvalues(msg.quaternion))[:,2]
                yaw=math.atan2(normal[1],normal[0])-math.radians(cam['qr_plane_yaw_offset_deg'])
                if abs(wrap(yaw-self.pose[2])) > math.pi/2:
                    yaw=wrap(yaw+math.pi)
                self.normal=yaw
                self.normal_at=time.monotonic()
            except ValueError:
                return

    def ring_cb(self,msg):
        with self.lock:
            if self.state!='SEARCH':
                return
            matched=self.observation_pose(msg)
            if matched is None:
                return
            try:
                position,yaw=fuse_ring(xyz(msg.pose.position),rotation(qvalues(msg.pose.orientation))[:,2],
                                       matched[0],matched[1],self.cfg)
            except ValueError:
                return
            tolerance=math.radians(self.cfg['control']['yaw_tolerance_deg'])
            if abs(wrap(yaw-self.pose[2])) > tolerance:
                self.samples.clear()
                return
            self.samples.append((time.monotonic(),position,yaw))
            acq=self.cfg['acquisition']
            if len(self.samples) < acq['samples'] or self.samples[-1][0]-self.samples[0][0] > acq['window_s']:
                return
            positions=np.array([item[1] for item in self.samples])
            angles=np.array([item[2] for item in self.samples])
            mean_yaw=math.atan2(np.sin(angles).mean(),np.cos(angles).mean())
            if (np.max(positions.std(axis=0)) > acq['position_std_m'] or
                    np.std([wrap(a-mean_yaw) for a in angles]) > math.radians(acq['yaw_std_deg'])):
                return
            estimate=PoseStamped()
            estimate.header.frame_id=self.cfg['map']['frame_id']
            estimate.header.stamp=rospy.Time.now()
            estimate.pose.position.x,estimate.pose.position.y,estimate.pose.position.z=positions.mean(axis=0)
            estimate.pose.orientation.z=math.sin(mean_yaw/2)
            estimate.pose.orientation.w=math.cos(mean_yaw/2)
            self.plan_stamp=estimate.header.stamp
            self.state_to('WAIT_ROUTE')
            self.ring_pub.publish(estimate)

    def route_cb(self,msg):
        with self.lock:
            if (self.state!='WAIT_ROUTE' or msg.header.stamp!=self.plan_stamp or
                    msg.header.frame_id!=self.cfg['map']['frame_id'] or len(msg.poses)!=4):
                return
            points=[]
            for pose in msg.poses:
                try:
                    r=rotation(qvalues(pose.pose.orientation))
                except ValueError:
                    return
                p=xyz(pose.pose.position)
                if not np.isfinite(p).all() or not all(lo<=v<=hi for v,lo,hi in
+                        zip(p,self.cfg['map']['min_xyz_m'],self.cfg['map']['max_xyz_m'])):
                    return
                points.append(tuple(p)+(math.atan2(r[1,0],r[0,0]),))
            self.route=points
            self.goal=points[0]
            self.state_to('PRE_RING')

    def start(self,_):
        with self.lock:
            if self.state not in ('IDLE','DONE'):
                return TriggerResponse(False,'Mission already active or held; land and restart the node')
            try:
                validate(self.cfg)
            except (ValueError,KeyError,TypeError) as error:
                return TriggerResponse(False,str(error))
            self.route=None
            self.samples.clear()
            self.history.clear()
            self.normal=None
            self.landing_sent=False
            self.start_stamp=rospy.Time.now()
            self.last_velocity=np.zeros(3)
            self.state_to('TAKEOFF')
            self.takeoff_pub.publish(Empty())
            return TriggerResponse(True,'Takeoff requested; waiting for valid flight-map localization')

    def stop(self,_):
        with self.lock:
            self.state_to('HOLD')
            self.send_zero()
            return TriggerResponse(True,'Held; use land service or manual control')

    def land(self,_):
        with self.lock:
            self.state_to('LAND')
            self.landing_sent=False
            self.send_zero()
            return TriggerResponse(True,'Landing requested')

    def send_zero(self):
        self.last_velocity=np.zeros(3)
        self.cmd_pub.publish(Twist())

    def send_target(self,target,yaw_rate=None):
        position,_,yaw=self.pose
        body,angular=body_velocity(position,yaw,target,self.cfg['control'])
        # Limit acceleration in normal flight; stop/invalid localization bypasses the ramp.
        delta=body-self.last_velocity
        maximum=self.cfg['control']['acceleration_mps2']/20.
        if np.linalg.norm(delta)>maximum:
            delta*=maximum/np.linalg.norm(delta)
        body=self.last_velocity+delta
        self.last_velocity=body
        command=Twist()
        command.linear.x,command.linear.y,command.linear.z=body
        command.angular.z=angular if yaw_rate is None else yaw_rate
        self.cmd_pub.publish(command)
        goal=PoseStamped()
        goal.header.frame_id=self.cfg['map']['frame_id']
        goal.header.stamp=rospy.Time.now()
        goal.pose.position.x,goal.pose.position.y,goal.pose.position.z=target[:3]
        goal.pose.orientation.z,goal.pose.orientation.w=math.sin(target[3]/2),math.cos(target[3]/2)
        self.goal_pub.publish(goal)

    def arrived(self,target):
        p,_,yaw=self.pose
        ok=(np.linalg.norm(p-np.array(target[:3])) <= self.cfg['control']['position_tolerance_m']
            and abs(wrap(target[3]-yaw)) <= math.radians(self.cfg['control']['yaw_tolerance_deg']))
        if not ok:
            self.arrived_at=None
            return False
        if self.arrived_at is None:
            self.arrived_at=time.monotonic()
        return time.monotonic()-self.arrived_at >= self.cfg['control']['dwell_s']

    def step(self):
        if self.state in ('IDLE','DONE'):
            return
        if self.state=='HOLD':
            self.send_zero()
            return
        if self.state=='LAND':
            if not self.landing_sent:
                self.send_zero()
                self.land_pub.publish(Empty())
                self.landing_sent=True
            if (self.range is not None and time.monotonic()-self.range_at < 0.5 and
                    self.range < self.cfg['flight']['landed_tof_m']):
                if self.arrived_at is None:
                    self.arrived_at=time.monotonic()
                elif time.monotonic()-self.arrived_at > 1.:
                    self.state_to('DONE')
            else:
                self.arrived_at=None
            return  # Do not fight the onboard landing controller with cmd_vel.
        if not self.localized():
            self.send_zero()
            if self.state!='TAKEOFF' or time.monotonic()-self.state_at > self.cfg['flight']['takeoff_timeout_s']:
                self.state_to('HOLD')
            return
        p,_,yaw=self.pose
        if not all(lo<=v<=hi for v,lo,hi in zip(p,self.cfg['map']['min_xyz_m'],self.cfg['map']['max_xyz_m'])):
            self.state_to('HOLD')
            self.send_zero()
            return
        if self.state=='TAKEOFF':
            if self.hold is None:
                self.hold=(p[0],p[1],self.cfg['flight']['takeoff_height_m'],yaw)
            self.send_target(self.hold)
            if self.arrived(self.hold):
                self.hold=tuple(p)+(yaw,)
                self.state_to('SEARCH')
        elif self.state=='SEARCH':
            if time.monotonic()-self.state_at > self.cfg['acquisition']['search_timeout_s']:
                self.state_to('HOLD')
                self.send_zero()
                return
            if self.normal is not None and time.monotonic()-self.normal_at < self.cfg['detection']['max_age_s']:
                target=self.hold[:3]+(self.normal,)
                self.send_target(target)
            else:
                self.samples.clear()
                self.send_target(self.hold,self.cfg['acquisition']['search_yaw_rate_rps'])
        elif self.state=='WAIT_ROUTE':
            self.send_zero()
            if time.monotonic()-self.state_at > self.cfg['planning']['timeout_s']:
                self.state_to('HOLD')
        elif self.state=='PRE_RING':
            self.send_target(self.goal)
            if self.arrived(self.goal):
                self.goal=self.route[2]
                self.state_to('CROSS_RING')
        elif self.state=='CROSS_RING':
            start,end=np.array(self.route[0][:3]),np.array(self.route[2][:3])
            axis=(end-start)/np.linalg.norm(end-start)
            cross_track=np.linalg.norm((p-start)-np.dot(p-start,axis)*axis)
            clearance=self.cfg['ring']['inner_diameter_m']/2-self.cfg['flight']['drone_radius_m']-self.cfg['flight']['clearance_m']
            if cross_track > clearance or abs(wrap(self.goal[3]-yaw)) > math.radians(self.cfg['flight']['cross_yaw_limit_deg']):
                self.state_to('HOLD')
                self.send_zero()
                return
            self.send_target(self.goal)
            if self.arrived(self.goal):
                self.goal=self.route[3]
                self.state_to('GO_LAND')
        elif self.state=='GO_LAND':
            self.send_target(self.goal)
            if self.arrived(self.goal):
                self.state_to('LAND')
        if self.state in ('PRE_RING','CROSS_RING','GO_LAND') and time.monotonic()-self.state_at > self.cfg['flight']['segment_timeout_s']:
            self.state_to('HOLD')
            self.send_zero()

    def run(self):
        try:
            while not rospy.is_shutdown():
                with self.lock:
                    self.step()
                time.sleep(0.05)
        finally:
            if self.state not in ('IDLE','DONE','LAND'):
                self.send_zero()


if __name__=='__main__':
    rospy.init_node('mission_control')
    Mission().run()
'''.replace('\n+','\n'))

# Each standalone launch expects /ring_mission to have already been loaded.
for name in ('detection','route_planner'):
    put(name,'launch/'+name+'.launch',f'''<launch>
  <node pkg="{name}" type="{name}_node.py" name="{name}" output="screen" />
</launch>
''')
put('mission_control','launch/mission.launch','''
<launch>
  <arg name="config" default="$(find mission_control)/config/mission.yaml" />
  <arg name="with_driver" default="false" />
  <arg name="drone_namespace" default="/" />
  <rosparam command="load" file="$(arg config)" ns="ring_mission" />
  <include if="$(arg with_driver)" file="$(find rmtt_driver)/launch/rmtt_bringup.launch">
    <arg name="drone_name" value="$(arg drone_namespace)" />
  </include>
  <include file="$(find detection)/launch/detection.launch" />
  <include file="$(find route_planner)/launch/route_planner.launch" />
  <node pkg="mission_control" type="mission_control_node.py" name="mission_control" output="screen" />
</launch>
''')
# Preserve measurements already entered by the user in the previous file.
import yaml
previous=yaml.safe_load(Path('/home/yl/my_project/tt_ws/src/rmtt_ros/rmtt_tracker/config/ring_mission.yaml').read_text())
cfg={
'parameters_confirmed':False,
'map':{'frame_id':'map','length_m':previous['map']['length_m'],'width_m':previous['map']['width_m'],
       'min_xyz_m':[0.,0.,0.],'max_xyz_m':[0.,0.,0.]},
'ring':previous['ring'], 'landing':previous['landing'],
'camera':{'frame_id':'camera_link','pitch_deg':0.,'yaw_deg':0.,'translation_body_m':[0.,0.,0.], 'qr_plane_yaw_offset_deg':0.},
'localization':{'convention_confirmed':False,'input_frame_id':'map','position_scale_m':1.,
                'expected_pad_id':12,'timeout_s':0.5,'image_pose_skew_s':0.15},
'detection':{'qr_content':'nwpu','qr_min_side_px':40.,'qr_max_reprojection_error_px':2.5,'max_age_s':0.5,
             'width':360,'height':270,'min_radius_px':20,'max_radius_px':120,'hough_threshold':30.,
             'min_range_m':0.3,'max_range_m':4.,'max_range_obliquity_deg':20.},
'acquisition':{'samples':8,'window_s':2.,'position_std_m':0.05,'yaw_std_deg':4.,'height_error_m':0.2,
               'search_yaw_rate_rps':0.15,'search_timeout_s':60.},
'planning':{'spacing_m':0.05,'timeout_s':3.},
'control':{'kp_position':0.6,'kp_yaw':0.8,'max_speed_mps':0.15,'max_yaw_rate_rps':0.3,
            'acceleration_mps2':0.2,'position_tolerance_m':0.05,'yaw_tolerance_deg':4.,'dwell_s':0.6},
'flight':{'takeoff_height_m':1.,'takeoff_timeout_s':12.,'segment_timeout_s':40.,'drone_radius_m':0.15,
           'clearance_m':0.05,'cross_yaw_limit_deg':10.,'landed_tof_m':0.12},
'topics':{'image':'/image_raw','camera_info':'/camera_info','pose':'/pose','pad_id':'/mission_pad_id',
           'tof':'/tof_btm','cmd_vel':'/cmd_vel','takeoff':'/takeoff','land':'/land',
           'plane_camera':'/detection/plane_orientation_camera','ring_camera':'/detection/ring_pose_camera',
           'ring_map':'/mission/ring_pose_map','waypoints':'/mission/waypoints','path':'/mission/path',
           'target':'/mission/target','state':'/mission/state'}}
put('mission_control','config/mission.yaml', '''# 唯一任务参数入口；长度为米，控制角速度为 rad/s，带 _deg 的角度为度。
# 保留了旧配置已有测量值。0 值仍需填写；确认参数与定位轴向后才能启动任务。
# map min/max 是实际验证过的定位有效边界，不是直接把毯子长宽当作有效范围。
# /pose 必须是以定位毯为固定参考、z向上、右手系的机身姿态；不自动猜测轴向。
# position_scale_m: ROS米制用1.0；仅在实际确认输入是厘米时才用0.01。
# 所有相机外参暂为0占位，需测量相机朝下角和相机相对机身位置。
'''+yaml.safe_dump(cfg,allow_unicode=True,sort_keys=False))
p=ROOT/'mission_control/CMakeLists.txt'
p.write_text(p.read_text()+'''install(DIRECTORY config/ DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config)
install(FILES README.md DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
''')
p=ROOT/'mission_control/package.xml'
s=p.read_text().replace('</package>','<exec_depend>detection</exec_depend><exec_depend>route_planner</exec_depend><exec_depend>rmtt_driver</exec_depend></package>')
p.write_text(s)
print('Staged three ROS packages:',ROOT)
