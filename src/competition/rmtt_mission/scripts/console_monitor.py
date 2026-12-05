#!/usr/bin/env python3
"""Small colored terminal dashboard for the UAV gate mission."""

import argparse
import json
import math
import os
import sys
import threading

import rospy
from geometry_msgs.msg import PoseArray, PoseStamped
from std_msgs.msg import String

from rmtt_navigation.msg import NavigationStatus, RoutePath


STATE_NAMES = {
    'RING': 'Stage 1: visual ring crossing',
    'CARPET': 'Stage 2: carpet navigation',
    'IDLE': 'Idle',
    'TAKEOFF': 'Takeoff',
    'RECOGNIZE': 'Gate recognition',
    'CROSS': 'Gate crossing',
    'LAND': 'Landing',
    'COMPLETE': 'Complete',
    'ABORTED': 'Aborted',
}

PHASE_NAMES = {
    'plan': 'Waiting for a usable carpet route; destination retained',
    'takeoff_wait': 'Driver takeoff',
    'search': 'Searching for ring',
    'confirm_ring': 'Confirming consecutive ring images',
    'reacquire_ring': 'Ring lost; holding position',
    'align_roundness': 'Image roundness alignment',
    'align_fixed_yaw': 'Fixed yaw alignment',
    'align': 'Horizontal circle alignment at search height',
    'descend': 'Lower in place to crossing height; ignore circle',
    'traverse': 'Flying forward until new carpet pose; ignore circle',
    'acquire_pose': 'Waiting for stable carpet localization',
    'to_start': 'Navigating to route start',
    'enter_map': 'Entering carpet from localized position',
    'to_via': 'Navigating to current intermediate waypoint',
    'to_goal': 'Navigating to goal',
    'wait': 'Waiting',
    'height': 'Climb to search height',
    'travel': 'Flying to target',
    'scan': 'Scanning',
    'approach': 'Approaching gate',
    'through': 'Flying through gate',
    'descend': 'Descending',
    'ground_range_confirmed': 'Landed',
    'hold': 'Holding',
}


def yaw_from_quaternion(quaternion):
    sin_yaw = 2.0 * (
        quaternion.w * quaternion.z + quaternion.x * quaternion.y
    )
    cos_yaw = 1.0 - 2.0 * (
        quaternion.y * quaternion.y + quaternion.z * quaternion.z
    )
    return math.atan2(sin_yaw, cos_yaw)


def pose_text(pose):
    position = pose.position
    yaw_degrees = math.degrees(yaw_from_quaternion(pose.orientation))
    return 'x={:+.3f} m | y={:+.3f} m | z={:+.3f} m | yaw={:+.2f} deg'.format(
        position.x, position.y, position.z, yaw_degrees
    )


class Palette:
    def __init__(self, enabled):
        self.enabled = enabled

    def paint(self, text, code):
        if not self.enabled:
            return str(text)
        return '\033[{}m{}\033[0m'.format(code, text)

    def bold(self, text):
        return self.paint(text, '1')

    def red(self, text):
        return self.paint(text, '1;31')

    def green(self, text):
        return self.paint(text, '1;32')

    def yellow(self, text):
        return self.paint(text, '1;33')

    def magenta(self, text):
        return self.paint(text, '1;35')

    def cyan(self, text):
        return self.paint(text, '1;36')


class ConsoleMonitor:
    def __init__(self, arguments):
        self.arguments = arguments
        self.colors = Palette(
            sys.stdout.isatty()
            and not arguments.no_color
            and 'NO_COLOR' not in os.environ
        )
        self.lock = threading.RLock()
        self.pose = None
        self.mission = None
        self.route = None
        self.navigation = None
        self.candidates = None
        self.features = None

        if arguments.mode == 'mission':
            rospy.Subscriber(
                arguments.pose_topic, PoseStamped, self.on_pose, queue_size=1
            )
            rospy.Subscriber(
                arguments.mission_topic, String, self.on_mission, queue_size=1
            )
            rospy.Subscriber(
                arguments.route_topic, RoutePath, self.on_route, queue_size=1
            )
            rospy.Subscriber(
                arguments.navigation_topic,
                NavigationStatus,
                self.on_navigation,
                queue_size=1,
            )
        else:
            rospy.Subscriber(arguments.features_topic, String, self.on_features, queue_size=1)
            rospy.Subscriber(
                arguments.candidates_topic,
                PoseArray,
                self.on_candidates,
                queue_size=1,
            )

        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self.render_loop)
        self.thread.daemon = True
        self.thread.start()
        rospy.on_shutdown(self.shutdown)

    def on_features(self, message):
        with self.lock:
            try:
                self.features = json.loads(message.data)
            except (ValueError, TypeError):
                self.features = None

    def on_pose(self, message):
        with self.lock:
            self.pose = message

    def on_mission(self, message):
        with self.lock:
            try:
                self.mission = json.loads(message.data)
            except (TypeError, ValueError):
                self.mission = {'state': 'UNKNOWN', 'phase': ''}

    def on_route(self, message):
        with self.lock:
            self.route = message

    def on_navigation(self, message):
        with self.lock:
            self.navigation = message

    def on_candidates(self, message):
        with self.lock:
            self.candidates = message

    def state_color(self, state, text):
        if state in ('COMPLETE', 'CROSS'):
            return self.colors.green(text)
        if state == 'ABORTED':
            return self.colors.red(text)
        if state in ('TAKEOFF', 'LAND'):
            return self.colors.yellow(text)
        if state == 'RECOGNIZE':
            return self.colors.magenta(text)
        return self.colors.cyan(text)

    def header(self, title):
        return [
            self.colors.cyan('=' * 78),
            self.colors.bold(title),
            self.colors.cyan('-' * 78),
        ]

    def mission_lines(self):
        mission = self.mission or {}
        state = str(mission.get('state', 'WAITING'))
        phase = str(mission.get('phase', ''))
        task = STATE_NAMES.get(state, state.title())
        if phase:
            task += ' / ' + PHASE_NAMES.get(phase, phase.title())

        lines = self.header('UAV MISSION')
        lines.append('{} {}'.format(
            self.colors.bold('Current Task    :'),
            self.state_color(state, task),
        ))

        if (self.pose is None or not 0 <= (rospy.Time.now() - self.pose.header.stamp).to_sec() <= 1.0):
            current_text = self.colors.yellow('Waiting for localization')
        else:
            current_text = pose_text(self.pose.pose)
        lines.append('{} {}'.format(
            self.colors.bold('Current Position:'), current_text
        ))

        path = [] if self.route is None else self.route.path.poses
        if not path:
            target_text = self.colors.yellow('Waiting for next waypoint')
        else:
            waypoint_index = 0
            if (
                    self.navigation is not None
                    and self.navigation.route_id == self.route.route_id):
                waypoint_index = min(
                    int(self.navigation.waypoint_index), len(path) - 1
                )
            target_text = pose_text(path[waypoint_index].pose)
        lines.append('{} {}'.format(
            self.colors.bold('Target Position :'), target_text
        ))
        if mission.get('state') == 'RING' and mission.get('target_height_m') is not None:
            measured = mission.get('measured_height_m')
            lines.append('Height: target={:.2f} m | ToF={}'.format(
                mission['target_height_m'], 'waiting' if measured is None else '{:.2f} m'.format(measured)))
        if mission.get('reason'):
            lines.append(self.colors.red('Reason: ' + str(mission['reason'])))
        if mission.get('state') == 'RING' and mission.get('vision_reason'):
            lines.append(self.colors.yellow(str(mission['vision_reason'])))
        lines.append(self.colors.cyan('=' * 78))
        return lines

    def perception_lines(self):
        lines = self.header('GATE PERCEPTION')
        if self.features is not None:
            f = self.features
            age = rospy.Time.now().to_sec() - float(f.get('stamp', 0))
            if f.get('detected') and 0 <= age <= 1.0:
                lines.extend([
                    'Roundness       : {:.3f}'.format(f['roundness']),
                    'Bearing         : {:+.2f} deg (left positive)'.format(math.degrees(f['bearing'])),
                    'Ring diameter   : {:.1f} px'.format(f['diameter_px']),
                ])
            else:
                lines.append(self.colors.yellow('No fresh ring image: ' + str(f.get('reason', ''))))
            lines.append(self.colors.cyan('=' * 78))
            return lines
        poses = [] if self.candidates is None else self.candidates.poses
        if not poses:
            gate_text = self.colors.yellow('Not detected')
        else:
            # Candidates are ordered by reprojection quality; show only the best one.
            gate_text = self.colors.green(pose_text(poses[0]))
        lines.append('{} {}'.format(
            self.colors.bold('Gate Position   :'), gate_text
        ))
        lines.append(self.colors.cyan('=' * 78))
        return lines

    def render_loop(self):
        while not self.stop_event.is_set() and not rospy.is_shutdown():
            with self.lock:
                if self.arguments.mode == 'mission':
                    lines = self.mission_lines()
                else:
                    lines = self.perception_lines()
            try:
                sys.stdout.write('\033[2J\033[H\033[?25l')
                sys.stdout.write('\n'.join(lines) + '\n')
                sys.stdout.flush()
            except (IOError, OSError):
                return
            self.stop_event.wait(1.0 / self.arguments.refresh_rate)

    def shutdown(self):
        self.stop_event.set()
        try:
            sys.stdout.write('\033[?25h\033[0m\n')
            sys.stdout.flush()
        except (IOError, OSError):
            pass


def parse_arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('mission', 'perception'))
    parser.add_argument('--refresh-rate', type=float, default=4.0)
    parser.add_argument('--no-color', action='store_true')
    parser.add_argument('--pose-topic', default='/gate_sim/pose')
    parser.add_argument('--features-topic', default='/gate_mission/perception/image_features')
    parser.add_argument('--mission-topic', default='/gate_mission/mission/status')
    parser.add_argument('--route-topic', default='/gate_mission/navigation/path')
    parser.add_argument(
        '--navigation-topic', default='/gate_mission/navigation/status'
    )
    parser.add_argument(
        '--candidates-topic',
        default='/gate_mission/perception/gate_candidates',
    )
    arguments = parser.parse_args(rospy.myargv(argv=sys.argv)[1:])
    if not math.isfinite(arguments.refresh_rate) or arguments.refresh_rate <= 0.0:
        parser.error('--refresh-rate must be greater than zero')
    return arguments


if __name__ == '__main__':
    args = parse_arguments()
    rospy.init_node('uav_console_monitor_' + args.mode, anonymous=True)
    ConsoleMonitor(args)
    rospy.spin()
