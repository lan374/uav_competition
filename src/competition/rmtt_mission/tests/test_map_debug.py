"""Read-only monitor data fidelity, state reset, and bounded display history."""
import ast
import json
from pathlib import Path
import tempfile
import unittest

import test_competition as helpers
from rmtt_mission.map_debug import parse_log, closest_pose, map_settings
from map_debug_node import LiveState


class MapDebugTest(unittest.TestCase):
    def setUp(self):
        self.settings = helpers.load('rmtt_mission/config/mission.yaml')

    def test_map_uses_the_same_coordinates_and_inflation_as_mission(self):
        m = map_settings(self.settings)
        self.assertEqual(m['start'], [-1.25, -1.25])
        self.assertEqual(m['goal'], [1.25, 1.25])
        self.assertEqual(m['vias'], [[.40, -1.10], [1.05, -.40]])
        self.assertEqual(m['bounds'], [-1.5, 1.5, -1.5, 1.5])
        self.assertEqual(m['radars'][0]['x'], -.3)
        self.assertEqual(m['radars'][0]['y'], -.45)
        self.assertAlmostEqual(m['radars'][0]['radius'], .5)
        self.assertAlmostEqual(m['radars'][0]['planning_radius'], .6)

    def test_log_preserves_xy_yaw_and_shanghai_event_time(self):
        text = '''[rosout][INFO] 2026-12-05 11:22:04,374: Pose input: frame=map stamp=1796440924.373 age=0.001 s xyz=(-1.210, -1.550, 1.420) yaw=+1.449 rad accepted=True
[rosout][INFO] 2026-12-05 11:22:04,390: Carpet entry: pose=(-1.210, -1.550), entry=(-1.210, -1.350)
[rosout][INFO] 2026-12-05 11:22:05,411: Mission: CARPET/to_start -> CARPET/to_goal
[rosout][ERROR] 2026-12-05 11:22:12,066: Mission stopped: Map boundary
[rosout][INFO] 2026-12-05 11:22:12,067: Mission: CARPET/to_goal -> ABORTED/hold
[rosout][INFO] 2026-12-05 11:22:12,124: Pose input: frame=map stamp=1796440932.123 age=0.001 s xyz=(-0.360, -1.030, 1.420) yaw=+1.379 rad accepted=True
[rosout][INFO] 2026-12-05 11:22:12,125: Pose input: frame=camera stamp=1796440932.124 age=0.001 s xyz=(100, 100, 100) yaw=0 rad accepted=False
'''
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'gate_mission-mission-2.log'
            path.write_text(text)
            data = parse_log(folder, self.settings)
        self.assertEqual(len(data['poses']), 2)
        self.assertEqual(data['first'][1:], [-1.21, -1.55, 1.42, 1.449])
        error = next(e for e in data['events'] if e['kind'] == 'error')
        self.assertAlmostEqual(error['stamp'], 1796440932.066)
        self.assertEqual(closest_pose(data, error['stamp'])[1:3], [-.36, -1.03])
        self.assertEqual(data['route'], [])  # Do not invent a planned path from telemetry.
        self.assertEqual(next(e for e in data['events'] if e['kind'] == 'entry')['target'], [-1.21, -1.35])
        json.dumps(data, allow_nan=False)

    def test_log_without_pose_is_reported_not_replaced_with_origin(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'gate_mission-mission-2.log'
            path.write_text('Mission: IDLE/ -> RING/takeoff_wait')
            with self.assertRaisesRegex(ValueError, 'No recorded Pose'):
                parse_log(path, self.settings)

    def test_live_history_downsampling_keeps_first_and_latest(self):
        state = LiveState(self.settings, '/pose')
        for i in range(100):
            state.pose([100 + i * .05, i * .01, -.5, 1.4, .2])
        data = state.snapshot()
        self.assertGreater(len(data['poses']), 10)
        self.assertLess(len(data['poses']), 35)
        self.assertEqual(data['first'][1], 0)
        self.assertAlmostEqual(data['poses'][-1][1], .99)
        state.pose([200, float('nan'), 0, 0, 0])
        self.assertEqual(state.snapshot()['poses'][-1], data['poses'][-1])

    def test_new_flight_resets_display_only_once(self):
        state = LiveState(self.settings, '/pose')
        state.pose([100, -1, -1, 1.4, 0])
        message = dict(state='RING', phase='takeoff_wait', stamp=101, reason='')
        state.status(message)
        self.assertIsNone(state.snapshot()['first'])
        state.pose([102, -.8, -.9, 1.4, 0])
        state.status(message)
        self.assertEqual(state.snapshot()['first'][1:3], [-.8, -.9])
        state.route([[0, 0], [1.25, 1.25]])
        state.status(dict(state='CARPET', phase='enter_map', stamp=103,
                          reason='Entering carpet: position=(-1.56, 1.35), entry=(-1.35, 1.35)'))
        self.assertEqual(state.snapshot()['entry'], [-1.35, 1.35])
        json.dumps(state.snapshot(), allow_nan=False)

    def test_live_map_records_waypoint_change_without_phase_change(self):
        state = LiveState(self.settings, '/pose')
        state.status(dict(state='CARPET', phase='to_via', via_index=0, stamp=100))
        state.status(dict(state='CARPET', phase='to_via', via_index=1, stamp=101))
        snapshot = state.snapshot()
        self.assertEqual(snapshot['mission']['via_index'], 1)
        self.assertEqual([e['via_index'] for e in snapshot['events']], [0, 1])

    def test_replay_records_actual_second_waypoint_target_from_route_log(self):
        text = """[rosout][INFO] 2026-12-05 14:00:00,000: Pose input: frame=map stamp=1796450400.0 age=0.001 s xyz=(0.400, -1.100, 1.500) yaw=+0.000 rad accepted=True
[rosout][INFO] 2026-12-05 14:00:00,100: Carpet route: destination=to_via via_index=1 start=(0.400, -1.100) target=(1.050, -0.400) points=[(0.4, -1.1), (1.05, -0.4)]
[rosout][INFO] 2026-12-05 14:00:00,101: Mission: CARPET/plan -> CARPET/to_via
"""
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'gate_mission-mission-2.log'
            path.write_text(text)
            data = parse_log(path, self.settings)
        target = next(e for e in data['events'] if e['kind'] == 'target')
        self.assertEqual(target['via_index'], 1)
        self.assertEqual(target['target'], [1.05, -.4])
        self.assertEqual(data['route'], [])  # No unrecorded path is invented.

    def test_monitor_has_no_flight_publishers_or_service_calls(self):
        path = helpers.ROOT / 'rmtt_mission/scripts/map_debug_node.py'
        tree = ast.parse(path.read_text())
        forbidden = {'Publisher', 'ServiceProxy', 'publish', 'call_service'}
        calls = [node.func.attr for node in ast.walk(tree)
                 if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)]
        self.assertFalse(forbidden.intersection(calls))


if __name__ == '__main__':
    unittest.main()
