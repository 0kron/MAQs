#!/usr/bin/env python3
"""
ROS 2 perception node for Unitree Go2 (works on real Go2 & Gazebo sim).

Supports toggling inference models live at runtime via ROS 2 parameters:
  ros2 param set /maq_vision_node enable_hazmat_vit true
  ros2 param set /maq_vision_node enable_acuity_vit true
  ros2 param set /maq_vision_node enable_gauge_vit true
  ros2 param set /maq_vision_node enable_apriltag true
  ros2 param set /maq_vision_node enable_qr true
  ros2 param set /maq_vision_node enable_yolo true
"""

import json
import os
import time
from pathlib import Path
from typing import Dict, Optional

import cv2
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from maq_vision.vit_classifier import ViTClassifier


def _default_models_dir() -> Path:
    """Resolve models/ directory (prefers source tree when symlink-installed)."""
    src_models = Path(__file__).resolve().parent.parent / 'models'
    if src_models.exists():
        return src_models
    return Path(get_package_share_directory('maq_vision')) / 'models'


class MaqVisionNode(Node):
    def __init__(self):
        super().__init__('maq_vision_node')

        default_models = str(_default_models_dir())

        # Topic & runtime configuration parameters
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('models_dir', default_models)
        self.declare_parameter('inference_hz', 5.0)
        self.declare_parameter('publish_annotated_image', True)
        self.declare_parameter('yolo_model_path', os.path.join(default_models, 'yolo', 'best.pt'))
        self.declare_parameter('yolo_conf', 0.45)

        # Runtime model toggles (change anytime with `ros2 param set`)
        self.declare_parameter('enable_qr', True)
        self.declare_parameter('enable_apriltag', False)
        self.declare_parameter('enable_acuity_vit', False)
        self.declare_parameter('enable_hazmat_vit', False)
        self.declare_parameter('enable_gauge_vit', False)
        self.declare_parameter('enable_yolo', False)

        self.models_dir_ = Path(self.get_parameter('models_dir').value)
        self.inference_hz_ = float(self.get_parameter('inference_hz').value)
        self.publish_annotated_ = bool(self.get_parameter('publish_annotated_image').value)
        self.yolo_model_path_ = str(self.get_parameter('yolo_model_path').value)
        self.yolo_conf_ = float(self.get_parameter('yolo_conf').value)

        self.flags_: Dict[str, bool] = {
            'enable_qr': bool(self.get_parameter('enable_qr').value),
            'enable_apriltag': bool(self.get_parameter('enable_apriltag').value),
            'enable_acuity_vit': bool(self.get_parameter('enable_acuity_vit').value),
            'enable_hazmat_vit': bool(self.get_parameter('enable_hazmat_vit').value),
            'enable_gauge_vit': bool(self.get_parameter('enable_gauge_vit').value),
            'enable_yolo': bool(self.get_parameter('enable_yolo').value),
        }

        # Lazy-loaded model instances (only loaded into memory when enabled)
        self.bridge_ = CvBridge()
        self.qr_detector_ = cv2.QRCodeDetector()
        self.aruco_detector_ = None
        self.vit_models_: Dict[str, Optional[ViTClassifier]] = {
            'acuity': None,
            'hazmat': None,
            'gauge': None,
        }
        self.yolo_model_ = None
        self.last_infer_time_ = 0.0

        # Pre-load any models enabled at startup
        self._sync_loaded_models()

        # React to live `ros2 param set` calls
        self.add_on_set_parameters_callback(self._on_params_changed)

        image_topic = str(self.get_parameter('image_topic').value)
        self.sub_ = self.create_subscription(
            Image,
            image_topic,
            self.image_callback,
            qos_profile_sensor_data,
        )
        self.det_pub_ = self.create_publisher(String, '/maq_vision/detections', 10)
        self.img_pub_ = self.create_publisher(Image, '/maq_vision/annotated_image', 10)

        active = [k.replace('enable_', '') for k, v in self.flags_.items() if v]
        self.get_logger().info(
            f'maq_vision_node listening on {image_topic} | models_dir={self.models_dir_} | active={active}'
        )

    def _on_params_changed(self, params: list[Parameter]) -> SetParametersResult:
        for p in params:
            if p.name in self.flags_:
                self.flags_[p.name] = bool(p.value)
                self.get_logger().info(f'Runtime toggle: {p.name} = {self.flags_[p.name]}')
            elif p.name == 'inference_hz':
                self.inference_hz_ = max(0.5, float(p.value))
            elif p.name == 'publish_annotated_image':
                self.publish_annotated_ = bool(p.value)
            elif p.name == 'yolo_conf':
                self.yolo_conf_ = float(p.value)
            elif p.name == 'yolo_model_path':
                self.yolo_model_path_ = str(p.value)
                self.yolo_model_ = None  # reload next time YOLO is enabled

        self._sync_loaded_models()
        return SetParametersResult(successful=True)

    def _sync_loaded_models(self) -> None:
        if self.flags_['enable_apriltag'] and self.aruco_detector_ is None:
            try:
                aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
                aruco_params = cv2.aruco.DetectorParameters()
                self.aruco_detector_ = cv2.aruco.ArucoDetector(aruco_dict, aruco_params)
                self.get_logger().info('Loaded OpenCV AprilTag 36h11 detector')
            except Exception as exc:
                self.get_logger().error(f'Failed to init AprilTag detector: {exc}')

        vit_specs = {
            'acuity': ('enable_acuity_vit', 'acuity_vit/acuity_vit_best.onnx', 'acuity_vit/labels.json'),
            'hazmat': ('enable_hazmat_vit', 'hazmat_vit/hazmat_vit_best.onnx', 'hazmat_vit/labels.json'),
            'gauge': ('enable_gauge_vit', 'gauge_vit/gauge_vit_best.onnx', 'gauge_vit/labels.json'),
        }
        for key, (flag_name, onnx_rel, labels_rel) in vit_specs.items():
            if self.flags_[flag_name] and self.vit_models_[key] is None:
                onnx_path = self.models_dir_ / onnx_rel
                labels_path = self.models_dir_ / labels_rel
                try:
                    self.vit_models_[key] = ViTClassifier(
                        str(onnx_path),
                        str(labels_path) if labels_path.exists() else None,
                    )
                    self.get_logger().info(f'Loaded {key} ViT model from {onnx_path}')
                except Exception as exc:
                    self.get_logger().error(f'Failed to load {key} ViT ({onnx_path}): {exc}')

        if self.flags_['enable_yolo'] and self.yolo_model_ is None:
            try:
                from ultralytics import YOLO
                self.yolo_model_ = YOLO(self.yolo_model_path_)
                self.get_logger().info(f'Loaded YOLO model from {self.yolo_model_path_}')
            except Exception as exc:
                self.get_logger().error(f'Failed to load YOLO ({self.yolo_model_path_}): {exc}')

    def image_callback(self, msg: Image) -> None:
        now = time.monotonic()
        if self.inference_hz_ > 0 and (now - self.last_infer_time_) < (1.0 / self.inference_hz_):
            return
        self.last_infer_time_ = now

        frame = self.bridge_.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        annotated = frame.copy() if self.publish_annotated_ else None
        detections = []
        hud_lines = []

        # 1. QR Code
        if self.flags_['enable_qr']:
            qr_text, pts, _ = self.qr_detector_.detectAndDecode(frame)
            if qr_text:
                detections.append({'model': 'qr', 'label': qr_text, 'conf': 1.0})
                hud_lines.append(f'QR: {qr_text}')
                if annotated is not None and pts is not None:
                    cv2.polylines(annotated, [pts.astype(int)], True, (0, 255, 0), 2)

        # 2. AprilTag (36h11)
        if self.flags_['enable_apriltag'] and self.aruco_detector_ is not None:
            corners, ids, _ = self.aruco_detector_.detectMarkers(frame)
            if ids is not None:
                for tag_id, c in zip(ids.flatten(), corners):
                    detections.append({'model': 'apriltag', 'label': str(int(tag_id)), 'conf': 1.0})
                    hud_lines.append(f'AprilTag: {int(tag_id)}')
                    if annotated is not None:
                        cv2.polylines(annotated, [c.astype(int)], True, (255, 200, 0), 2)

        # 3. ViT Classifiers (Acuity, Hazmat, Gauge)
        for key, flag_name in (
            ('acuity', 'enable_acuity_vit'),
            ('hazmat', 'enable_hazmat_vit'),
            ('gauge', 'enable_gauge_vit'),
        ):
            model = self.vit_models_.get(key)
            if self.flags_[flag_name] and model is not None:
                label, conf = model.predict(frame)
                detections.append({'model': f'{key}_vit', 'label': label, 'conf': round(conf, 4)})
                hud_lines.append(f'{key}_vit: {label} ({conf:.2f})')

        # 4. YOLO Object Detection
        if self.flags_['enable_yolo'] and self.yolo_model_ is not None:
            results = self.yolo_model_.predict(frame, conf=self.yolo_conf_, verbose=False)
            for r in results:
                for box in r.boxes:
                    cls_id = int(box.cls[0])
                    conf = float(box.conf[0])
                    label = str(r.names.get(cls_id, cls_id))
                    x1, y1, x2, y2 = [int(v) for v in box.xyxy[0].tolist()]
                    detections.append({
                        'model': 'yolo',
                        'label': label,
                        'conf': round(conf, 4),
                        'bbox': [x1, y1, x2, y2],
                    })
                    if annotated is not None:
                        cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 165, 255), 2)
                        cv2.putText(
                            annotated, f'{label} {conf:.2f}', (x1, max(20, y1 - 6)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 165, 255), 2,
                        )

        if detections:
            out = String()
            out.data = json.dumps(detections)
            self.det_pub_.publish(out)

        if annotated is not None:
            for idx, line in enumerate(hud_lines):
                cv2.putText(
                    annotated, line, (12, 26 + idx * 24),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2,
                )
            img_msg = self.bridge_.cv2_to_imgmsg(annotated, encoding='bgr8')
            img_msg.header = msg.header
            self.img_pub_.publish(img_msg)


def main(args=None):
    rclpy.init(args=args)
    node = MaqVisionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
