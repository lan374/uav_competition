"""Exercise the real driver callback and SDK encoder without any drone connection."""
import importlib.util
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from std_msgs.msg import ColorRGBA
from robomaster.led import TelloLed

scripts = Path(__file__).resolve().parents[1] / 'scripts'
sys.path.insert(0, str(scripts))
spec = importlib.util.spec_from_file_location('rmtt_driver_node', str(scripts / 'rmtt_node.py'))
node = importlib.util.module_from_spec(spec)
spec.loader.exec_module(node)


class LedCallbackTest(unittest.TestCase):
    def test_green_channels_reach_sdk_as_integers(self):
        lamp = Mock()
        node.RoboMasterTelloTalent._led_cb(
            SimpleNamespace(led=lamp), ColorRGBA(r=0.0, g=255.0, b=0.0))
        values = lamp.set_led.call_args.args
        self.assertEqual(values, (0, 255, 0))
        self.assertTrue(all(type(v) is int for v in values))

    def test_real_sdk_encodes_green_and_radar_yellow_without_decimal_points(self):
        client = Mock()
        client.send_sync_msg.return_value.get_proto.return_value.resp = 'led ok'
        lamp = TelloLed(SimpleNamespace(client=client))
        for rgb, expected in (((0., 255., 0.), 'EXT led 0 255 0'),
                              ((255., 255., 0.), 'EXT led 255 255 0')):
            node.RoboMasterTelloTalent._led_cb(
                SimpleNamespace(led=lamp), ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2]))
            msg = client.send_sync_msg.call_args.args[0]
            self.assertEqual(msg.get_proto().text_cmd, expected)


if __name__ == '__main__':
    unittest.main()
