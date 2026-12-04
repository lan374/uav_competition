#!/usr/bin/env python3
"""Run the current mission in isolated Gazebo; assess flow, not real tuning."""
import argparse
import copy
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import time
import yaml


def free_port():
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        return sock.getsockname()[1]


def fixtures(out, gate_x, collisions=True):
    # A simple fixture is intentional: no competition map or realistic texture.
    pieces = []
    for i in range(96):
        a = 2 * math.pi * i / 96
        pose = '%.8f %.8f %.8f %.8f 0 0' % (gate_x, .42 * math.cos(a), 1.7 + .42 * math.sin(a), a)
        geometry = '<geometry><box><size>0.04 0.04 0.028</size></box></geometry>'
        collision = '<collision name="c">%s</collision>' % geometry if collisions else ''
        pieces.append('<link name="rim_%d"><pose>%s</pose><visual name="v">%s'
                      '<material><ambient>0.03 0.03 0.03 1</ambient><diffuse>0.03 0.03 0.03 1</diffuse></material>'
                      '</visual>%s</link>' % (i, pose, geometry, collision))
    (out / 'flow.world').write_text('''<sdf version="1.6"><world name="flow">
<physics type="ode"><max_step_size>0.001</max_step_size><real_time_update_rate>1000</real_time_update_rate></physics>
<scene><ambient>0.8 0.8 0.8 1</ambient><background>0.7 0.7 0.7 1</background><shadows>false</shadows></scene>
<light name="sun" type="directional"><pose>0 0 10 0 0 0</pose><diffuse>0.8 0.8 0.8 1</diffuse><direction>0 0 -1</direction></light>
<model name="ground"><static>true</static><link name="ground"><collision name="c"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry></collision><visual name="v"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry><material><ambient>0.7 0.7 0.7 1</ambient></material></visual></link></model>
<model name="flow_ring"><static>true</static>''' + ''.join(pieces) + '</model></world></sdf>')
    (out / 'flow_quadrotor.xacro').write_text('''<robot name="quadrotor" xmlns:xacro="http://www.ros.org/wiki/xacro">
<xacro:include filename="$(find hector_quadrotor_description)/urdf/quadrotor_base.urdf.xacro"/>
<xacro:quadrotor_base_macro/>
<xacro:include filename="$(find hector_sensors_description)/urdf/generic_camera.urdf.xacro"/>
<xacro:generic_camera name="front_cam" parent="base_link" ros_topic="camera/image" cam_info_topic="camera/camera_info" update_rate="30" res_x="640" res_y="480" image_format="R8G8B8" hfov="90">
<origin xyz="0.30 0 -0.25" rpy="0 0 0"/>
</xacro:generic_camera>
<xacro:include filename="$(find hector_quadrotor_gazebo)/urdf/quadrotor_plugins.gazebo.xacro"/>
</robot>''')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case', choices=('fixed', 'cw', 'ccw'), default='fixed')
    parser.add_argument('--vision', choices=('gazebo', 'fixture'), default='gazebo',
                        help='Native rendered camera or controlled raw-image flow fixture')
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--timeout', type=float, default=240, help='Wall-clock test timeout in seconds')
    parser.add_argument('--fixture-gate-x', type=float, default=.6,
                        help='Controlled-flow fixture plane X in metres; ignored by native camera cases')
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    out = args.output.resolve()
    if out.exists() and any(out.iterdir()):
        parser.error('Output directory must be empty or new')
    out.mkdir(parents=True, exist_ok=True)
    base_path = root / 'config/mission.yaml'
    original = base_path.read_bytes()
    base = yaml.safe_load(original)
    cfg = copy.deepcopy(base)
    if not math.isfinite(args.fixture_gate_x) or not 0.1 <= args.fixture_gate_x <= 2.5:
        parser.error('Fixture plane must be within the test map: 0.1 to 2.5 m')
    gate_x = args.fixture_gate_x if args.vision == 'fixture' else 1.5
    carpet_x = gate_x + .05
    cfg['frames']['map_frame'] = 'world'
    cfg['gate']['use_yaw'] = args.case == 'fixed'
    cfg['visual_servo']['search_yaw_direction'] = 'cw' if args.case == 'cw' else 'ccw'
    cfg['camera']['calibration'] = dict(image_width=640, image_height=480, distortion_model='plumb_bob',
        camera_matrix={'data': [320., 0., 320., 0., 320., 240., 0., 0., 1.]},
        distortion_coefficients={'data': [0.] * 5})
    cfg['camera']['extrinsics']['mount_pitch_down_deg'] = 0.
    cfg['camera']['extrinsics']['translation_m'] = [.30, 0., -.25]
    cfg['map'].update(bounds=dict(x_min_m=-1., x_max_m=3.5, y_min_m=-2., y_max_m=2.), obstacles=[])
    cfg['carpet_navigation'].update(start_xy_m=[gate_x + .3, 0.], goal_xy_m=[gate_x + .8, .4])
    (out / 'mission_sim_resolved.yaml').write_text(yaml.safe_dump(cfg, allow_unicode=True, sort_keys=False))
    differences = []
    def diff(a, b, path=''):
        if isinstance(a, dict) and isinstance(b, dict):
            for key in sorted(set(a) | set(b)):
                diff(a.get(key), b.get(key), path + '/' + key)
        elif a != b:
            differences.append(dict(parameter=path, real=a, simulation=b))
    diff(base, cfg)
    (out / 'config_differences.json').write_text(json.dumps(differences, indent=2) + '\n')
    fixtures(out, gate_x, collisions=args.vision == 'gazebo')
    # Create a private local graph; never use the user's current ROS master.
    os.environ.update(ROS_MASTER_URI='http://127.0.0.1:%d' % free_port(), ROS_IP='127.0.0.1',
                      ROS_HOME=str(out / 'ros_home'), ROS_LOG_DIR=str(out / 'ros_logs'),
                      GAZEBO_MASTER_URI='http://127.0.0.1:%d' % free_port(),
                      GAZEBO_MODEL_DATABASE_URI='', LIBGL_ALWAYS_SOFTWARE='1')
    os.environ.pop('ROS_HOSTNAME', None)
    import rospy
    from std_msgs.msg import String
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image
    from cv_bridge import CvBridge
    import cv2
    from std_srvs.srv import Trigger
    log = (out / 'launch.log').open('w')
    yaw = 0 if args.case == 'fixed' else (1.4 if args.case == 'cw' else -1.4)
    proc = subprocess.Popen(['roslaunch', 'rmtt_sim_adapter', 'competition_flow_sim.launch',
        'mission_config:=' + str(out / 'mission_sim_resolved.yaml'),
        'world_file:=' + str(out / 'flow.world'), 'model_file:=' + str(out / 'flow_quadrotor.xacro'),
        'vision_fixture:=' + str(args.vision == 'fixture').lower(),
        'initial_yaw:=' + str(yaw),
        'carpet_x:=' + str(carpet_x),
        'image_topic:=' + ('/flow/image_fixture' if args.vision == 'fixture' else '/front_cam/camera/image')],
        stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    report = dict(case=args.case, vision=args.vision, passed=False, ros_master=os.environ['ROS_MASTER_URI'],
                  gate_x=gate_x, carpet_x=carpet_x,
                  ring_collision_enabled=args.vision == 'gazebo',
                  real_config_sha256=hashlib.sha256(original).hexdigest(), phases=[], search_commands=[],
                  detected_frames=0, tracking_frames=0, carpet_samples=0, latest_pose=None)
    started = time.monotonic()
    status = {}
    latest_image = None
    saved_images = set()
    bridge = CvBridge()
    events = (out / 'events.jsonl').open('w')
    def on_status(msg):
        nonlocal status
        status = json.loads(msg.data)
        phase = status['state'] + '/' + status['phase']
        if not report['phases'] or phase != report['phases'][-1]['phase']:
            row = dict(phase=phase, stamp=status['stamp'], reason=status['reason'])
            report['phases'].append(row)
            events.write(json.dumps(row) + '\n'); events.flush()
            print(json.dumps(row), flush=True)
            if latest_image is not None and phase not in saved_images:
                saved_images.add(phase)
                cv2.imwrite(str(out / ('camera_' + phase.replace('/', '_') + '.png')),
                            bridge.imgmsg_to_cv2(latest_image, 'bgr8'))
    def on_image(msg):
        nonlocal latest_image
        latest_image = msg
    def on_pose(msg):
        p = msg.pose.pose.position
        report['latest_pose'] = [p.x, p.y, p.z]
        q = msg.pose.pose.orientation
        report['latest_yaw'] = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    def on_carpet(msg):
        report['carpet_samples'] += 1
        if report['carpet_samples'] == 1:
            report['first_carpet_x'] = msg.pose.position.x
            report['first_carpet_stamp'] = msg.header.stamp.to_sec()
    def on_feature(msg):
        data = json.loads(msg.data)
        if data.get('detected'):
            report['detected_frames'] += 1
            report['tracking_frames'] += int(data.get('tracking_mode') == 'track')
    def on_command(msg):
        if status.get('phase') == 'search' and abs(msg.twist.angular.z) > .01:
            report['search_commands'].append([msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z])
    try:
        # Wait for master availability before initializing the test observer.
        import xmlrpc.client
        master = xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI'])
        while time.monotonic() - started < 60:
            if proc.poll() is not None:
                raise RuntimeError('Simulation launch exited before master startup')
            try:
                master.getPid('/flow_test'); break
            except OSError:
                time.sleep(.2)
        else:
            raise RuntimeError('ROS master startup timed out')
        rospy.init_node('flow_test_observer', disable_signals=True)
        rospy.Subscriber('/gate_mission/mission/status', String, on_status, queue_size=100)
        rospy.Subscriber('/ground_truth/state', Odometry, on_pose, queue_size=1)
        rospy.Subscriber('/flow/image_fixture' if args.vision == 'fixture' else '/front_cam/camera/image',
                         Image, on_image, queue_size=1)
        rospy.Subscriber('/flow/pose', PoseStamped, on_carpet, queue_size=10)
        rospy.Subscriber('/gate_mission/perception/image_features', String, on_feature, queue_size=10)
        rospy.Subscriber('/gate_mission/mission/command_preview', TwistStamped, on_command, queue_size=20)
        while report['latest_pose'] is None and time.monotonic() - started < 65:
            time.sleep(.1)
        if report['latest_pose'] is None:
            raise RuntimeError('Gazebo quadrotor odometry unavailable')
        time.sleep(1)
        rospy.wait_for_service('/gate_mission/mission/start', timeout=30)
        start = rospy.ServiceProxy('/gate_mission/mission/start', Trigger)
        reply = None
        for _ in range(60):
            reply = start()
            if reply.success:
                break
            time.sleep(.25)
        if not reply.success:
            raise RuntimeError('Start rejected: ' + reply.message)
        print(reply.message, flush=True)
        while time.monotonic() - started < args.timeout:
            if proc.poll() is not None:
                raise RuntimeError('Simulation launch exited')
            if status.get('state') in ('LAND', 'ABORTED'):
                raise RuntimeError('Mission stopped: ' + status.get('reason', ''))
            if status.get('state') == 'COMPLETE':
                break
            time.sleep(.2)
        else:
            raise RuntimeError('Wall-clock timeout; last status: ' + json.dumps(status))
        phases = {p['phase'] for p in report['phases']}
        required = {'RING/height', 'RING/traverse', 'CARPET/to_start', 'CARPET/to_goal', 'COMPLETE/hold'}
        if not required <= phases or report.get('first_carpet_x', 0) < carpet_x:
            raise RuntimeError('Incomplete phase coverage or premature carpet localization')
        if args.case != 'fixed':
            commands = report['search_commands']
            sign = -1 if args.case == 'cw' else 1
            if not commands or any(x != 0 or y != 0 or z * sign <= 0 for x, y, z in commands):
                raise RuntimeError('Search direction/zero-translation assertion failed')
        report['passed'] = True
    except Exception as exc:
        report['error'] = str(exc)
        print('FAIL: ' + str(exc), flush=True)
    finally:
        report['last_status'] = status
        commands = report['search_commands']
        sign = -1 if args.case == 'cw' else 1
        report['search_direction_verified'] = (None if args.case == 'fixed' else
            bool(commands) and all(x == 0 and y == 0 and z * sign > 0 for x, y, z in commands))
        report['elapsed_wall_s'] = time.monotonic() - started
        report['real_config_unchanged'] = base_path.read_bytes() == original
        if not report['real_config_unchanged']:
            report['passed'] = False
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGTERM)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
        log.close(); events.close()
        (out / 'result.json').write_text(json.dumps(report, indent=2) + '\n')
        print('PASS' if report['passed'] else 'FAIL', str(out / 'result.json'), flush=True)
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
