#!/usr/bin/env python3
"""
ROS 2 two-stage perception node for Unitree Go2 (works on real Go2 & Gazebo sim).

Stage 1: YOLO11n (`yolo11n_v2.onnx`) detects 12 RoboCupRescue classes.
Stage 2: When YOLO detects `hazmat_label`, `acuity_target`, or `pressure_gauge`,
         crops the bounding box (+8% padding) and runs the matching Stage-2 ViT
         (`hazmat_vit`, `acuity_vit`, `gauge_vit`) if that ViT is enabled.

Supports toggling models live at runtime via ROS 2 parameters:
  ros2 param set /maq_vision_node enable_yolo true
  ros2 param set /maq_vision_node enable_hazmat_vit true
  ros2 param set /maq_vision_node enable_acuity_vit true
  ros2 param set /maq_vision_node enable_gauge_vit true
  ros2 param set /maq_vision_node enable_apriltag true
  ros2 param set /maq_vision_node enable_qr true
"""

import json
import os
import time
from pathlib import Path
from typing import Dict, Optional

import cv2
import numpy as np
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


# Maps Stage-1 YOLO class name -> (vit_key, enable_flag_name, box_bgr_color)
STAGE2_TRIGGERS = {
    'hazmat_label': ('hazmat', 'enable_hazmat_vit', (0, 140, 255)),
    'acuity_target': ('acuity', 'enable_acuity_vit', (255, 180, 0)),
    'pressure_gauge': ('gauge', 'enable_gauge_vit', (255, 80, 220)),
}


def _default_models_dir() -> Path:
    """Resolve models/ directory (prefers source tree when symlink-installed)."""
    src_models = Path(__file__).resolve().parent.parent / 'models'
    if src_models.exists():
        return src_models
    return Path(get_package_share_directory('maq_vision')) / 'models'


def _default_yolo_path(models_dir: Path) -> str:
    for rel in ('yolo/yolo11n_v2.onnx', 'yolo/best.pt', 'yolo/best.onnx'):
        cand = models_dir / rel
        if cand.exists():
            return str(cand)
    return str(models_dir / 'yolo' / 'yolo11n_v2.onnx')


def _crop_with_pad(frame: np.ndarray, x1: int, y1: int, x2: int, y2: int, pad: float = 0.08) -> np.ndarray:
    h, w = frame.shape[:2]
    bw, bh = max(1, x2 - x1), max(1, y2 - y1)
    px, py = int(bw * pad), int(bh * pad)
    cx1 = max(0, x1 - px)
    cy1 = max(0, y1 - py)
    cx2 = min(w, x2 + px)
    cy2 = min(h, y2 + py)
    return frame[cy1:cy2, cx1:cx2]


def _center_square_crop(frame: np.ndarray) -> np.ndarray:
    h, w = frame.shape[:2]
    side = min(h, w)
    y0 = (h - side) // 2
    x0 = (w - side) // 2
    return frame[y0:y0 + side, x0:x0 + side]


class MaqVisionNode(Node):
    def __init__(self):
        super().__init__('maq_vision_node')

        default_models_path = _default_models_dir()
        default_models = str(default_models_path)

        # Topic & runtime configuration parameters
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('models_dir', default_models)
        self.declare_parameter('inference_hz', 5.0)
        self.declare_parameter('publish_annotated_image', True)
        self.declare_parameter('yolo_model_path', _default_yolo_path(default_models_path))
        self.declare_parameter('yolo_conf', 0.40)

        # Runtime model toggles (change anytime via launch args or `ros2 param set`)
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

        self._sync_loaded_models()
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
            f'maq_vision_node listening on {image_topic} | yolo={self.yolo_model_path_} | active={active}'
        )

    def _on_params_changed(self, params: list) -> SetParametersResult:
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
                new_path = str(p.value)
                if new_path != self.yolo_model_path_:
                    self.yolo_model_path_ = new_path
                    self.yolo_model_ = None
        self._sync_loaded_models()
        return SetParametersResult(successful=True)

    def _sync_loaded_models(self) -> None:
        if self.flags_['enable_apriltag'] and self.aruco_detector_ is None:
            try:
                aruco = cv2.aruco
                dictionary = aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_36h11)
                params = aruco.DetectorParameters()
                self.aruco_detector_ = aruco.ArucoDetector(dictionary, params)
                self.get_logger().info('Loaded AprilTag 36h11 detector')
            except Exception as exc:
                self.get_logger().error(f'Failed to init AprilTag detector: {exc}')

        vit_specs = {
            'acuity': ('enable_acuity_vit', 'acuity_vit/acuity_vit_best.onnx', 'acuity_vit/labels.json'),
            'hazmat': ('enable_hazmat_vit', 'hazmat_vit/hazmat_vit_best.onnx', 'hazmat_vit/labels.json'),
            'gauge': ('enable_gauge_vit', 'gauge_vit/gauge_vit_best.onnx', None),
        }
        for key, (flag_name, onnx_rel, labels_rel) in vit_specs.items():
            if self.flags_[flag_name] and self.vit_models_[key] is None:
                onnx_path = self.models_dir_ / onnx_rel
                labels_path = (self.models_dir_ / labels_rel) if labels_rel else None
                try:
                    self.vit_models_[key] = ViTClassifier(
                        str(onnx_path),
                        str(labels_path) if labels_path and labels_path.exists() else None,
                        task=key,
                    )
                    self.get_logger().info(f'Loaded {key} ViT model from {onnx_path}')
                except Exception as exc:
                    self.get_logger().error(f'Failed to load {key} ViT ({onnx_path}): {exc}')

        if self.flags_['enable_yolo'] and self.yolo_model_ is None:
            try:
                from ultralytics import YOLO
                self.yolo_model_ = YOLO(self.yolo_model_path_, task='detect')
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

        # 3. Stage-1 YOLO + Stage-2 Box-Cropped ViTs
        yolo_active = self.flags_['enable_yolo'] and self.yolo_model_ is not None
        if yolo_active:
            results = self.yolo_model_.predict(frame, conf=self.yolo_conf_, verbose=False)
            for r in results:
                for box in r.boxes:
                    cls_id = int(box.cls[0])
                    conf = float(box.conf[0])
                    label = str(r.names.get(cls_id, cls_id))
                    x1, y1, x2, y2 = [int(v) for v in box.xyxy[0].tolist()]

                    det_entry = {
                        'model': 'yolo',
                        'label': label,
                        'conf': round(conf, 4),
                        'bbox': [x1, y1, x2, y2],
                    }
                    box_color = (0, 220, 0)
                    display_text = f'{label} {conf:.2f}'

                    # Invoke matching Stage-2 ViT on the cropped bounding box
                    trigger = STAGE2_TRIGGERS.get(label)
                    if trigger is not None:
                        vit_key, flag_name, trig_color = trigger
                        vit_model = self.vit_models_.get(vit_key)
                        if self.flags_[flag_name] and vit_model is not None:
                            crop = _crop_with_pad(frame, x1, y1, x2, y2, pad=0.08)
                            if crop.size > 0:
                                res = vit_model.predict_detailed(crop)
                                sub_label = str(res['label'])
                                sub_conf = float(res['conf'])
                                det_entry['stage2'] = res
                                box_color = trig_color
                                display_text = f'{vit_key.upper()}: {sub_label} ({sub_conf * 100:.0f}%)'
                                detections.append({
                                    'model': f'{vit_key}_vit',
                                    'label': sub_label,
                                    'conf': round(sub_conf, 4),
                                    'bbox': [x1, y1, x2, y2],
                                })
                                hud_lines.append(display_text)

                    detections.append(det_entry)
                    if annotated is not None:
                        cv2.rectangle(annotated, (x1, y1), (x2, y2), box_color, 2)
                        cv2.putText(
                            annotated, display_text, (x1, max(20, y1 - 6)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, box_color, 2,
                        )
        else:
            # Standalone ViT fallback when YOLO is OFF (uses centered square crop)
            crop = _center_square_crop(frame)
            for key, flag_name in (
                ('acuity', 'enable_acuity_vit'),
                ('hazmat', 'enable_hazmat_vit'),
                ('gauge', 'enable_gauge_vit'),
            ):
                model = self.vit_models_.get(key)
                if self.flags_[flag_name] and model is not None:
                    res = model.predict_detailed(crop)
                    label, conf = str(res['label']), float(res['conf'])
                    detections.append({'model': f'{key}_vit', 'label': label, 'conf': round(conf, 4)})
                    hud_lines.append(f'{key}_vit: {label} ({conf:.2f})')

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
