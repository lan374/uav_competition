#!/usr/bin/env python3
"""Read-only localhost dashboard for live ROS poses or recorded mission logs."""
import argparse
from collections import deque
import json
import math
from pathlib import Path
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import webbrowser

import yaml
from rmtt_mission.configuration import resolve_settings
from rmtt_mission.map_debug import ENTRY, map_settings, parse_log, render_log_map


class LiveState:
    def __init__(self, settings, source):
        self.lock = threading.RLock()
        self.sample_stamp = None
        self.data = dict(mode='live', source=source, map=map_settings(settings), poses=deque(maxlen=2500),
                         first=None, events=deque(maxlen=100), route=[], mission={}, received_at=None, entry=None)

    def pose(self, row):
        if len(row) != 5 or not all(map(math.isfinite, row)):
            return
        with self.lock:
            data = self.data
            data['received_at'] = time.time()
            if data['first'] is None:
                data['first'] = row
            if data['poses'] and self.sample_stamp is not None and row[0] - self.sample_stamp < .2:
                data['poses'][-1] = row
            else:
                data['poses'].append(row)
                self.sample_stamp = row[0]

    def status(self, message):
        with self.lock:
            data = self.data
            previous = data['mission']
            state, phase = message.get('state', ''), message.get('phase', '')
            via_index = message.get('via_index', 0)
            changed = (state, phase, via_index) != (previous.get('state'), previous.get('phase'), previous.get('via_index', 0))
            if changed and state == 'RING' and phase == 'takeoff_wait':
                data['poses'].clear(); data['events'].clear()
                data['first'], data['route'], data['entry'] = None, [], None
                self.sample_stamp = None
            data['mission'] = dict(state=state, phase=phase, via_index=via_index, reason=message.get('reason', ''))
            stamp = float(message.get('stamp', time.time()))
            entry = ENTRY.search(message.get('reason', ''))
            if entry:
                point = [float(entry[1]), float(entry[2])]
                if point != data['entry']:
                    data['events'].append(dict(stamp=stamp, kind='entry', target=point, message='进入定位毯'))
                data['entry'] = point
            if changed:
                data['events'].append(dict(stamp=stamp, kind='transition', state=state, phase=phase, via_index=via_index,
                                           message=state + '/' + phase))
                if state == 'ABORTED':
                    data['events'].append(dict(stamp=stamp, kind='error', message=message.get('reason', '')))

    def route(self, points):
        with self.lock:
            self.data['route'] = points

    def snapshot(self):
        with self.lock:
            return dict(self.data, poses=list(self.data['poses']), events=list(self.data['events']))


def handler_for(snapshot, html):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path.split('?', 1)[0] == '/api/state':
                payload = json.dumps(snapshot(), ensure_ascii=False, allow_nan=False).encode()
                content_type = 'application/json; charset=utf-8'
            elif self.path in ('/', '/index.html'):
                payload = html.read_bytes() if isinstance(html, Path) else html
                content_type = 'text/html; charset=utf-8'
            else:
                self.send_error(404); return
            self.send_response(200)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(payload)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(payload)

        def log_message(self, *args):
            pass
    return Handler


def main():
    package = Path(__file__).resolve().parents[1]
    if not (package / 'web/map_debug.html').is_file():
        import rospkg
        package = Path(rospkg.RosPack().get_path('rmtt_mission'))
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default=str(package / 'config/mission.yaml'))
    parser.add_argument('--log', help='Replay a mission log file or a ROS run directory; no ROS master needed')
    parser.add_argument('--export', help='Export a standalone PNG from --log, then exit')
    parser.add_argument('--port', type=int, default=8767)
    parser.add_argument('--no-browser', action='store_true')
    parser.add_argument('--pose-topic', default='/pose')
    parser.add_argument('--path-topic', default='/gate_mission/navigation/path')
    parser.add_argument('--status-topic', default='/gate_mission/mission/status')
    args, ros_args = parser.parse_known_args()
    # roslaunch passes private remappings; reject accidental misspelled CLI flags.
    if any(':=' not in arg for arg in ros_args):
        parser.error('unrecognized arguments: ' + ' '.join(ros_args))
    if args.export and not args.log:
        parser.error('--export requires --log')
    settings = resolve_settings(yaml.safe_load(Path(args.config).read_text()))
    rospy = None
    if args.log:
        data = parse_log(args.log, settings)
        if args.export:
            render_log_map(data, args.export)
            print('Map exported: ' + str(Path(args.export).resolve()))
            return
        snapshot = lambda: data
    else:
        import rospy
        from geometry_msgs.msg import PoseStamped
        from std_msgs.msg import String
        from rmtt_navigation.msg import RoutePath
        from rmtt_navigation.geometry import pose_values
        rospy.init_node('uav_map_debug', anonymous=True, disable_signals=True)
        model = LiveState(settings, args.pose_topic)
        frame = settings['frames']['map_frame']

        def on_pose(msg):
            if msg.header.frame_id != frame:
                rospy.logwarn_throttle(3.0, 'Map monitor: expected frame %s, received %s', frame, msg.header.frame_id)
                return
            try:
                p, yaw = pose_values(msg)
                model.pose([msg.header.stamp.to_sec(), *map(float, p), float(yaw)])
            except ValueError as exc:
                rospy.logwarn_throttle(3.0, 'Map monitor invalid pose: %s', exc)

        def on_path(msg):
            if msg.path.header.frame_id != frame:
                return
            try:
                points = [list(map(float, pose_values(p)[0][:2])) for p in msg.path.poses]
                current = model.snapshot()['poses']
                if current:
                    points.insert(0, current[-1][1:3])
                model.route(points)
            except ValueError:
                pass

        def on_status(msg):
            try:
                model.status(json.loads(msg.data))
            except (ValueError, TypeError, AttributeError):
                pass

        rospy.Subscriber(args.pose_topic, PoseStamped, on_pose, queue_size=1)
        rospy.Subscriber(args.path_topic, RoutePath, on_path, queue_size=1)
        rospy.Subscriber(args.status_topic, String, on_status, queue_size=1)
        snapshot = model.snapshot
    server = ThreadingHTTPServer(('127.0.0.1', args.port), handler_for(snapshot, package / 'web/map_debug.html'))
    print('Read-only map: http://127.0.0.1:%d/ (%s)' % (args.port, 'log replay' if args.log else 'live ROS'))
    if not args.no_browser:
        webbrowser.open('http://127.0.0.1:%d/' % args.port)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        if rospy is not None:
            rospy.signal_shutdown('Map monitor closed')


if __name__ == '__main__':
    main()
