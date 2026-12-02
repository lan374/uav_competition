#!/usr/bin/env python3
"""Offline images/video -> tracked ellipses and timing; no ROS nodes or commands."""
import argparse
import copy
import csv
import json
import math
from pathlib import Path
import time

import cv2
import numpy as np
import yaml
from rmtt_mission.configuration import resolve_settings, perception_settings
from rmtt_perception.image_ring import RingImageDetector


def main():
    parser = argparse.ArgumentParser(description='离线圆环跟踪回放，不启动 ROS 或发布飞行指令')
    parser.add_argument('input', type=Path, help='本地图片或视频路径')
    parser.add_argument('--output', type=Path, required=True, help='新的输出目录，保存叠加画面、逐帧 CSV 和统计')
    parser.add_argument('--config', type=Path, default=Path(__file__).resolve().parents[1] / 'config/mission.yaml',
                        help='统一算法配置文件')
    parser.add_argument('--pixels-only', action='store_true', help='已校正截图或非机载相机：仅测像素跟踪，不验证内外参或角度')
    parser.add_argument('--fps', type=float, help='回放时间戳使用的帧率（不抽帧）；省略时沿用视频帧率')
    args = parser.parse_args()
    if not args.input.is_file():
        parser.error('Input must be an existing local file')
    if args.output.exists() and (not args.output.is_dir() or any(args.output.iterdir())):
        parser.error('Output directory must be new or empty')
    config = resolve_settings(yaml.safe_load(args.config.read_text()))
    calibration = copy.deepcopy(config['camera']['calibration'])
    image = cv2.imread(str(args.input)) if args.input.suffix.lower() in ('.png', '.jpg', '.jpeg', '.bmp', '.tif', '.tiff') else None
    capture = None if image is not None else cv2.VideoCapture(str(args.input))
    fps = args.fps if args.fps is not None else (1.0 if image is not None else capture.get(cv2.CAP_PROP_FPS))
    if not math.isfinite(fps) or fps <= 0:
        parser.error('No valid video frame rate; supply --fps')
    args.output.mkdir(parents=True, exist_ok=True)
    detector, writer, count = None, None, 0
    timings, modes, identities, detections = [], {}, set(), 0
    fields = ['frame', 'stamp_s', 'detected', 'track_id', 'tracking_mode', 'u', 'v', 'diameter_px', 'coverage', 'fit_error', 'processing_ms', 'reason']
    try:
        with (args.output / 'frames.csv').open('w', newline='') as stream:
            rows = csv.DictWriter(stream, fieldnames=fields)
            rows.writeheader()
            while True:
                if image is not None:
                    if count:
                        break
                    frame = image
                else:
                    ok, frame = capture.read()
                    if not ok:
                        break
                height, width = frame.shape[:2]
                if detector is None:
                    if args.pixels_only:
                        calibration.update(image_width=width, image_height=height)
                        calibration['camera_matrix']['data'] = [width, 0, width / 2, 0, width, height / 2, 0, 0, 1]
                        calibration['distortion_coefficients']['data'] = [0] * 5
                        config['camera']['extrinsics']['mount_pitch_down_deg'] = 0
                    detector = RingImageDetector(perception_settings(config), calibration)
                    if image is None:
                        writer = cv2.VideoWriter(str(args.output / 'tracked.avi'), cv2.VideoWriter_fourcc(*'MJPG'), fps, (width, height))
                        if not writer.isOpened():
                            raise ValueError('Cannot create output video')
                stamp = 1 + count / fps
                started = time.perf_counter()
                observation, debug = detector.detect(frame, stamp)
                duration = (time.perf_counter() - started) * 1000
                timings.append(duration)
                if observation:
                    detections += 1
                    mode = observation['tracking_mode']
                    modes[mode] = modes.get(mode, 0) + 1
                    if observation['track_id'] is not None:
                        identities.add(observation['track_id'])
                row = {key: value for key, value in (observation or {}).items() if key in fields}
                row.update(frame=count, stamp_s=stamp, detected=observation is not None, processing_ms=duration, reason=detector.reason)
                rows.writerow(row)
                if writer is None:
                    if not cv2.imwrite(str(args.output / 'tracked.png'), debug):
                        raise ValueError('Cannot write debug image')
                else:
                    writer.write(debug)
                count += 1
    finally:
        if capture is not None:
            capture.release()
        if writer is not None:
            writer.release()
    if not count:
        raise ValueError('Input contains no readable frames')
    summary = dict(input=str(args.input.resolve()), frames=count, detected=detections, modes=modes,
                   identities=sorted(identities), median_ms=float(np.median(timings)), p95_ms=float(np.percentile(timings, 95)),
                   pixels_only=args.pixels_only, imu_compensation=False,
                   note='Offline image evidence only; video timestamps derived from frame rate. No flight validation.')
    (args.output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
