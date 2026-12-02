"""在 map 坐标系中跨帧关联所有可行的平面位姿候选。"""
import math
from collections import deque
import numpy as np


def plane_angle(a, b):
    # 对真实平面而言，相差 180 度的两个法向表示同一个平面。
    return abs(math.atan2(math.sin(2 * (a - b)),
                          math.cos(2 * (a - b))) / 2.0)


class GateObservations:
    def __init__(self, config):
        self.cfg = config
        self.frames = deque(maxlen=150)
        self.latest = None
        self.last_stamp = -1.0

    def reset(self):
        self.frames.clear()
        self.latest = None
        self.last_stamp = -1.0

    def add(self, stamp, candidates, observer):
        if stamp <= self.last_stamp:
            return
        self.last_stamp = stamp
        self.latest = (stamp, candidates)
        if candidates:
            self.frames.append((stamp, candidates, np.asarray(observer).copy()))
        while self.frames and stamp - self.frames[0][0] > self.cfg['gate_observation_window']:
            self.frames.popleft()

    def confirmed(self, now):
        if self.latest is None or now - self.latest[0] > self.cfg['gate_observation_gap']:
            return None
        valid = []
        for center, yaw in self.latest[1]:
            matches, observers, ambiguous = [], [], False
            for stamp, candidates, observer in self.frames:
                if now - stamp > self.cfg['gate_observation_window']:
                    continue
                neighbors = [(p, a) for p, a in candidates
                             if np.linalg.norm(p - center) <= self.cfg['gate_association_distance']
                             and plane_angle(a, yaw) <= self.cfg['gate_association_yaw']]
                if neighbors:
                    matches.append(min(neighbors, key=lambda item: np.linalg.norm(item[0] - center)))
                    observers.append(observer)
                    ambiguous |= len(candidates) > 1
            if len(matches) < self.cfg['gate_confirm_frames']:
                continue
            if ambiguous:
                baseline = max(np.linalg.norm(a[:2] - b[:2]) for a in observers for b in observers)
                if baseline < self.cfg['ambiguity_baseline']:
                    continue
            mean = np.mean([m[0] for m in matches], axis=0)
            angles = [m[1] for m in matches]
            angle = math.atan2(np.mean(np.sin(2 * np.array(angles))), np.mean(np.cos(2 * np.array(angles)))) / 2
            if np.max(np.std([m[0] for m in matches], axis=0)) > self.cfg['gate_position_std']:
                continue
            if np.sqrt(np.mean([plane_angle(a, angle) ** 2 for a in angles])) > self.cfg['gate_yaw_std']:
                continue
            if not any(np.linalg.norm(mean - p) < 0.02 and
                       plane_angle(angle, a) < 0.02 for p, a in valid):
                valid.append((mean, angle))
        # 多个稳定解并存时不按最小重投影误差擅自选解。
        return valid[0] if len(valid) == 1 else None
