#!/usr/bin/env python3
"""同步前摄图像与定位位姿，发布圆框位姿候选，不发布飞行指令。"""
import json
import threading
import cv2
import numpy as np
import rospy
import yaml
import message_filters
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose, PoseArray, PoseStamped
from sensor_msgs.msg import Image
from std_msgs.msg import String
from tf.transformations import quaternion_matrix, quaternion_from_euler, quaternion_from_matrix
from rmtt_perception.vision import GateVision


class Perception:
    def __init__(self):
        self.settings = rospy.get_param('~')
        self.cfg = self._normalize_settings(self.settings)
        with open(self.cfg['camera_info_file'], encoding='utf-8') as stream:
            camera = yaml.safe_load(stream)
        self.vision = GateVision(self.cfg, camera)
        self.body_from_camera = np.eye(4)
        self.body_from_camera[:3, :3] = np.array(self.cfg['camera_in_body']['rotation']).reshape(3, 3)
        self.body_from_camera[:3, 3] = self.cfg['camera_in_body']['translation']
        r = self.body_from_camera[:3, :3]
        if not np.all(np.isfinite(self.body_from_camera)) or not np.allclose(r.T @ r, np.eye(3), atol=1e-5) or not np.isclose(np.linalg.det(r), 1):
            raise ValueError('相机外参必须包含有限平移和合法旋转矩阵')
        self.bridge, self.lock = CvBridge(), threading.Lock()
        self.last_stamp = rospy.Time(0)
        self.pub = rospy.Publisher('perception/gate_candidates', PoseArray, queue_size=1)
        self.camera_pub = rospy.Publisher('perception/gate_candidates_camera', PoseArray, queue_size=1)
        self.debug_pub = rospy.Publisher('perception/debug_image', Image, queue_size=1)
        self.status_pub = rospy.Publisher('perception/status', String, queue_size=1)
        self.image_sub = message_filters.Subscriber('image', Image, queue_size=1, buff_size=2**24)
        self.pose_sub = message_filters.Subscriber('pose', PoseStamped, queue_size=30)
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.image_sub, self.pose_sub], 30, self.cfg['sync_slop'], allow_headerless=False)
        self.sync.registerCallback(self.observe)

    @staticmethod
    def _normalize_settings(settings):
        """读取分组 YAML，并为视觉算法整理完整参数。"""
        frames = settings['frames']
        input_settings = settings['input']
        target = settings['target']
        gate = target['gate']
        extrinsics = settings['camera_extrinsics']
        ellipse = settings['ellipse_detection']
        color_filter = ellipse['color_filter']
        pose_estimation = settings['pose_estimation']
        return {
            'camera_info_file': settings['camera_info_file'],
            'map_frame': frames['map_frame'],
            'camera_optical_frame': frames['camera_optical_frame'],
            'sync_slop': input_settings['image_pose_sync_slop_s'],
            'max_image_age': input_settings['max_image_age_s'],
            'max_detection_rate': input_settings['max_detection_rate_hz'],
            'gate_center_height': gate['center_height_m'],
            'ring_inner_radius': gate['inner_radius_m'],
            'ring_outer_radius': gate['outer_radius_m'],
            'camera_in_body': {
                'translation': extrinsics['translation_m'],
                'rotation': np.asarray(extrinsics['rotation_matrix'], dtype=float).reshape(9).tolist(),
            },
            'coarse_width': ellipse['coarse_image_width_px'],
            'min_ellipse_axis': ellipse['min_minor_axis_px'],
            'min_ellipse_ratio': ellipse['min_axis_ratio'],
            'ellipse_fit_error': ellipse['max_normalized_fit_error'],
            'min_contour_fraction': ellipse['min_contour_fraction'],
            'max_ring_candidates': ellipse['max_candidate_count'],
            'use_color_filter': color_filter['enabled'],
            'inner_contour_only': color_filter['inner_contour_only'],
            'hsv_ranges': [(item['lower'], item['upper'])
                           for item in color_filter['hsv_ranges']],
            'morphology_kernel': color_filter['morphology_kernel_px'],
            'max_distance': pose_estimation['max_detection_distance_m'],
            'max_ring_reprojection_error': pose_estimation['max_ring_reprojection_error_px'],
            'circle_sample_count': pose_estimation['circle_sample_count'],
            'yaw_sample_count': pose_estimation['yaw_sample_count'],
            'seed_count': pose_estimation['seed_count'],
            'refinement_steps': pose_estimation['refinement_steps'],
            'ambiguity_error_margin': pose_estimation['ambiguity_error_margin_px'],
            'max_pose_candidates': pose_estimation['max_pose_candidate_count'],
        }

    def observe(self, image, pose):
        if not self.lock.acquire(False):
            return
        try:
            now = rospy.Time.now()
            age = (now - image.header.stamp).to_sec()
            if image.header.stamp.to_sec() <= 0 or age < 0 or age > self.cfg['max_image_age']:
                return
            if (image.header.stamp - self.last_stamp).to_sec() < 1.0 / self.cfg['max_detection_rate']:
                return
            self.last_stamp = image.header.stamp
            result = PoseArray()
            result.header.stamp, result.header.frame_id = image.header.stamp, self.cfg['map_frame']
            camera_result = PoseArray()
            camera_result.header.stamp, camera_result.header.frame_id = image.header.stamp, self.cfg['camera_optical_frame']
            diagnostic = {'stamp': image.header.stamp.to_sec(), 'candidates': 0, 'reason': ''}
            try:
                if pose.header.frame_id != self.cfg['map_frame']:
                    raise ValueError('定位消息坐标系与配置的 map 坐标系不一致')
                if abs((image.header.stamp - pose.header.stamp).to_sec()) > self.cfg['sync_slop']:
                    raise ValueError('图像与定位消息时间差超过限制')
                p, q = pose.pose.position, pose.pose.orientation
                quat = [q.x, q.y, q.z, q.w]
                if not np.all(np.isfinite([p.x, p.y, p.z] + quat)) or abs(np.linalg.norm(quat) - 1) > 0.05:
                    raise ValueError('无人机位姿包含无效数值或非法四元数')
                transform = quaternion_matrix(quat)
                transform[:3, 3] = [p.x, p.y, p.z]
                map_from_camera = transform @ self.body_from_camera
                bgr = self.bridge.imgmsg_to_cv2(image, desired_encoding='bgr8')
                if bgr.shape[:2] != (self.vision.height, self.vision.width):
                    raise ValueError('图像分辨率与相机标定不一致，拒绝自动缩放内参')
                ellipses = self.vision.ellipses(bgr)
                if self.debug_pub.get_num_connections():
                    overlay = bgr.copy()
                    for observation in ellipses:
                        color = ((255, 255, 0) if observation['radius'] == self.cfg['ring_inner_radius']
                                 else (0, 255, 255))
                        cv2.ellipse(overlay, observation['ellipse'], color, 2)
                    debug = self.bridge.cv2_to_imgmsg(overlay, encoding='bgr8')
                    debug.header = image.header
                    self.debug_pub.publish(debug)
                diagnostic['ellipse_count'] = len(ellipses)
                if not ellipses:
                    raise ValueError('没有检测到满足条件的圆环椭圆')
                candidates = self.vision.candidates(ellipses, map_from_camera)
                for center, yaw, _ in candidates:
                    candidate = Pose()
                    candidate.position.x, candidate.position.y, candidate.position.z = center
                    quat = quaternion_from_euler(0, 0, yaw)
                    candidate.orientation.x, candidate.orientation.y, candidate.orientation.z, candidate.orientation.w = quat
                    result.poses.append(candidate)
                    gate_in_map = quaternion_matrix(quat)
                    gate_in_map[:3, 3] = center
                    gate_in_camera = np.linalg.inv(map_from_camera) @ gate_in_map
                    relative = Pose()
                    relative.position.x, relative.position.y, relative.position.z = gate_in_camera[:3, 3]
                    relative.orientation.x, relative.orientation.y, relative.orientation.z, relative.orientation.w = quaternion_from_matrix(gate_in_camera)
                    camera_result.poses.append(relative)
                diagnostic['candidates'] = len(result.poses)
                diagnostic['reprojection_errors'] = [c[2] for c in candidates]
                diagnostic['reason'] = '正常' if candidates else '没有位姿候选通过几何检查'
            except (ValueError, cv2.error) as exc:
                diagnostic['reason'] = str(exc)
            self.pub.publish(result)
            self.camera_pub.publish(camera_result)
            self.status_pub.publish(String(data=json.dumps(diagnostic)))
        except Exception as exc:
            rospy.logwarn_throttle(2.0, '当前视觉帧已拒绝：%s', str(exc))
        finally:
            self.lock.release()


if __name__ == '__main__':
    rospy.init_node('perception')
    Perception()
    rospy.spin()
