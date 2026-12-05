#!/usr/bin/env python3
"""Read-only terminal display for the unchanged competition referee."""
import re
import threading

import rospy
from rosgraph_msgs.msg import Log
from std_msgs.msg import ColorRGBA, String


class ScoreConsole:
    def __init__(self):
        self.lock = threading.RLock()
        self.start = self.goal = self.radar = False
        self.elapsed = '等待裁判计时'
        self.last_line = None
        self.subscribers = [
            rospy.Subscriber('/mled', String, self.on_marker, queue_size=20),
            rospy.Subscriber('/led', ColorRGBA, self.on_led, queue_size=20),
            rospy.Subscriber('/rosout_agg', Log, self.on_log, queue_size=200),
        ]
        print('裁判终端：仅监听原版 /score，不发布任何控制或灯光指令。', flush=True)
        print('起点10 + 终点20 + 完赛未触雷20 = 自动核验项50分；'
              '起飞旋转20、穿环30、无人车20待人工确认，总分120。', flush=True)
        print('请与裁判同时启动；中途重启本显示节点无法找回此前事件。', flush=True)
        self.timer = rospy.Timer(rospy.Duration(1), self.display)

    @staticmethod
    def from_referee(msg):
        return getattr(msg, '_connection_header', {}).get('callerid') == '/score'

    def on_marker(self, msg):
        if not self.from_referee(msg):
            return
        with self.lock:
            if msg.data == '2':
                self.start = True
            elif msg.data == '3':
                self.goal = True

    def on_led(self, msg):
        if not self.from_referee(msg):
            return
        with self.lock:
            if msg.r == 255 and msg.g == 255 and msg.b == 0:
                self.radar = True

    def on_log(self, msg):
        if msg.name != '/score':
            return
        with self.lock:
            if msg.msg == 'start timing!':
                # Do not clear marker callbacks which may arrive first on a
                # different topic. Restart the full launch for a new attempt.
                self.elapsed = '0:00:00'
                print('裁判开始新一轮计时', flush=True)
            elif msg.msg.startswith('test time: '):
                self.elapsed = msg.msg[len('test time: '):]

    def render(self):
        points = 10 * self.start + 20 * self.goal + 20 * (self.goal and not self.radar)
        # Keep the original final timer value; trim only sub-second display noise.
        elapsed = re.sub(r'\.\d+$', '', self.elapsed)
        return ('[裁判] 耗时=%s | 起点=%s | 终点=%s | 雷达=%s | 自动核验分=%d/50 '
                '| 其余70分待确认' % (
                    elapsed, '已到(+10)' if self.start else '未到',
                    '已到(+20)' if self.goal else '未到',
                    '已触发(避雷0)' if self.radar else ('未触发(+20)' if self.goal else '未触发(待完赛)'),
                    points))

    def display(self, _):
        with self.lock:
            line = self.render()
            if line != self.last_line:
                print(line, flush=True)
                self.last_line = line


if __name__ == '__main__':
    rospy.init_node('score_console')
    console = ScoreConsole()
    rospy.spin()
