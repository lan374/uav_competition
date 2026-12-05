import importlib.util
from pathlib import Path
import threading
from types import SimpleNamespace
import unittest

spec = importlib.util.spec_from_file_location(
    'score_console', str(Path(__file__).resolve().parents[1] / 'scripts/score_console.py'))
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class ConsoleTest(unittest.TestCase):
    def setUp(self):
        self.c = module.ScoreConsole.__new__(module.ScoreConsole)
        self.c.lock = threading.RLock()
        self.c.start = self.c.goal = self.c.radar = False
        self.c.elapsed = '0:00:01.123456'

    def marker(self, data, caller='/score'):
        self.c.on_marker(SimpleNamespace(data=data, _connection_header={'callerid': caller}))

    def yellow(self, caller='/score'):
        self.c.on_led(SimpleNamespace(r=255, g=255, b=0, _connection_header={'callerid': caller}))

    def test_milestones_count_once_and_avoidance_only_after_finish(self):
        self.assertIn('自动核验分=0/50', self.c.render())
        for _ in range(10):
            self.marker('2')
        self.assertIn('自动核验分=10/50', self.c.render())
        for _ in range(10):
            self.marker('3')
        self.assertIn('自动核验分=50/50', self.c.render())
        self.assertIn('其余70分待确认', self.c.render())

    def test_radar_latches_and_removes_only_avoidance_points(self):
        self.yellow()
        self.marker('2')
        self.marker('3')
        self.assertIn('自动核验分=30/50', self.c.render())
        self.assertIn('已触发', self.c.render())

    def test_other_publishers_cannot_award_points_or_trigger_radar(self):
        self.marker('2', '/other')
        self.marker('3', '/other')
        self.yellow('/other')
        self.assertIn('自动核验分=0/50', self.c.render())
        self.assertFalse(self.c.radar)

    def test_goal_does_not_fabricate_start_or_other_flight_points(self):
        self.marker('3')
        self.assertIn('自动核验分=40/50', self.c.render())
        self.assertIn('起点=未到', self.c.render())

    def test_timer_follows_original_logs_and_keeps_completed_milestones(self):
        self.marker('2')
        self.c.on_log(SimpleNamespace(name='/score', msg='start timing!'))
        self.assertTrue(self.c.start)
        self.c.on_log(SimpleNamespace(name='/other', msg='test time: 9:00:00'))
        self.assertEqual(self.c.elapsed, '0:00:00')
        self.c.on_log(SimpleNamespace(name='/score', msg='test time: 0:00:32.987654'))
        self.assertIn('耗时=0:00:32 |', self.c.render())


if __name__ == '__main__':
    unittest.main()
