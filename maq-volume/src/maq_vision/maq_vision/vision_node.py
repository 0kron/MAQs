#!/usr/bin/env python3
"""
ROS 2 two-stage perception node for Unitree Go2 (real Go2 & Gazebo sim).

Supports BOTH:
  - /camera/image_raw/compressed (sensor_msgs/CompressedImage, 1280x720 JPEG ~60KB @ 15-20 FPS)
  - /camera/image_raw            (sensor_msgs/Image fallback for Gazebo / raw publishers)

Publishes crisp normalized detections on /maq_vision/detections (JSON) so the
competition UI renders vector boxes directly over the live 720p stream at zero
bandwidth overhead.
"""

import json
import os

os.environ.setdefault('OMP_NUM_THREADS', '4')
os.environ.setdefault('ORT_NUM_THREADS', '4')

import time
from pathlib import Path
from typing import Dict, Optional

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

from maq_vision.vit_classifier import ViTClassifier


# Maps Stage-1 YOLO class name -> (vit_key, enable_flag_name, box_bgr_color)
STAGE2_TRIGGERS = {
    'hazmat_label': ('hazmat', 'enable_hazmat_vit', (0, 140, 255)),
    'acuity_target': ('acuity', 'enable_acuity_vit', (255, 180, 0)),
    'pressure_gauge': ('gauge', 'enable_gauge_vit', (255, 80, 220)),
}


def _default_models_dir() -> Path:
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


def _ros_image_to_bgr(msg: Image) -> Optional[np.ndarray]:
    enc = (msg.encoding or '').lower()
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    if enc in ('bgr8', 'rgb8'):
        if raw.size < msg.height * msg.step:
            return None
        row = raw.reshape((msg.height, msg.step))
        img = row[:, :msg.width * 3].reshape((msg.height, msg.width, 3))
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if enc == 'rgb8' else img.copy()
    if enc in ('bgra8', 'rgba8'):
        row = raw.reshape((msg.height, msg.step))
        img = row[:, :msg.width * 4].reshape((msg.height, msg.width, 4))
        return cv2.cvtColor(img, cv2.COLOR_RGBA2BGR if enc == 'rgba8' else cv2.COLOR_BGRA2BGR)
    if enc == 'mono8':
        row = raw.reshape((msg.height, msg.step))
        img = row[:, :msg.width]
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    return None


def _bgr_to_ros_image(bgr: np.ndarray, header) -> Image:
    out = Image()
    out.header = header
    out.height, out.width = bgr.shape[:2]
    out.encoding = 'bgr8'
    out.is_bigendian = 0
    out.step = out.width * 3
    out.data = np.ascontiguousarray(bgr).tobytes()
    return out


class MaqVisionNode(Node):
    def __init__(self):
        super().__init__('maq_vision_node')

        default_models_path = _default_models_dir()
        default_models = str(default_models_path)

        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('models_dir', default_models)
        self.declare_parameter('inference_hz', 10.0)
        self.declare_parameter('publish_annotated_image', False)
        self.declare_parameter('yolo_model_path', _default_yolo_path(default_models_path))
        self.declare_parameter('yolo_conf', 0.25)

        self.declare_parameter('enable_qr', False)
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

        self.qr_detector_ = cv2.QRCodeDetector()
        self.aruco_detector_ = None
        self.vit_models_: Dict[str, Optional[ViTClassifier]] = {
            'acuity': None,
            'hazmat': None,
            'gauge': None,
        }
        self.yolo_model_ = None
        self.last_infer_time_ = 0.0
        self.last_compressed_time_ = 0.0

        self._sync_loaded_models()
        self.add_on_set_parameters_callback(self._on_params_changed)

        image_topic = str(self.get_parameter('image_topic').value)
        compressed_topic = image_topic.rstrip('/') + '/compressed'
        self.sub_comp_ = self.create_subscription(
            CompressedImage,
            compressed_topic,
            self.compressed_callback,
            qos_profile_sensor_data,
        )
        self.sub_raw_ = self.create_subscription(
            Image,
            image_topic,
            self.raw_callback,
            qos_profile_sensor_data,
        )
        self.det_pub_ = self.create_publisher(String, '/maq_vision/detections', 10)
        self.img_pub_ = self.create_publisher(Image, '/maq_vision/annotated_image', 10)

        active = [k.replace('enable_', '') for k, v in self.flags_.items() if v]
        self.get_logger().info(
            f'maq_vision_node listening on {compressed_topic} (+ {image_topic} fallback) | active={active}'
        )

    def _on_params_changed(self, params: list) -> SetParametersResult:
        previous = self.flags_.copy()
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
        unavailable = {
            "enable_yolo": self.yolo_model_ is None,
            "enable_apriltag": self.aruco_detector_ is None,
            **{f"enable_{key}_vit": model is None for key, model in self.vit_models_.items()},
        }
        for p in params:
            if p.value and unavailable.get(p.name):
                self.flags_ = previous
                label = p.name.removeprefix("enable_")
                return SetParametersResult(successful=False, reason=f"Failed to load {label}. Check vision logs.")
        if not any(self.flags_.values()):
            # Clear stale boxes on UI immediately when all toggles are turned off
            out = String()
            out.data = '[]'
            self.det_pub_.publish(out)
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
                if not Path(self.yolo_model_path_).is_file():
                    raise FileNotFoundError(self.yolo_model_path_)
                from ultralytics import YOLO
                self.yolo_model_ = YOLO(self.yolo_model_path_, task='detect')
                self.get_logger().info(f'Loaded YOLO model from {self.yolo_model_path_}')
            except Exception as exc:
                self.get_logger().error(f'Failed to load YOLO ({self.yolo_model_path_}): {exc}')

    def compressed_callback(self, msg: CompressedImage) -> None:
        self.last_compressed_time_ = time.monotonic()
        if not any(self.flags_.values()):
            return
        if self.inference_hz_ > 0 and (self.last_compressed_time_ - self.last_infer_time_) < (1.0 / self.inference_hz_):
            return
        buf = np.frombuffer(msg.data, dtype=np.uint8)
        frame = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        if frame is not None:
            self._process_frame(frame, msg.header)

    def raw_callback(self, msg: Image) -> None:
        now = time.monotonic()
        # Prefer compressed stream whenever it is active
        if (now - self.last_compressed_time_) < 2.0:
            return
        if not any(self.flags_.values()):
            return
        if self.inference_hz_ > 0 and (now - self.last_infer_time_) < (1.0 / self.inference_hz_):
            return
        frame = _ros_image_to_bgr(msg)
        if frame is not None:
            self._process_frame(frame, msg.header)

    def _process_frame(self, frame: np.ndarray, header) -> None:
        t_start = time.monotonic()
        self.last_infer_time_ = t_start
        H, W = frame.shape[:2]
        annotated = frame.copy() if self.publish_annotated_ else None
        detections = []
        hud_lines = []
        det_idx = 0

        # 1. QR Code
        if self.flags_['enable_qr']:
            try:
                qr_text, pts, _ = self.qr_detector_.detectAndDecode(frame)
            except Exception:
                qr_text, pts = '', None
            if qr_text:
                bbox_norm = [0.02, 0.02, 0.2, 0.1]
                if pts is not None and len(pts) > 0:
                    p = pts.reshape(-1, 2)
                    x1, y1 = float(p[:, 0].min()), float(p[:, 1].min())
                    x2, y2 = float(p[:, 0].max()), float(p[:, 1].max())
                    bbox_norm = [x1 / W, y1 / H, (x2 - x1) / W, (y2 - y1) / H]
                    if annotated is not None:
                        cv2.polylines(annotated, [p.astype(int)], True, (0, 255, 0), 2)
                detections.append({
                    'id': f'qr_{det_idx}',
                    'model': 'qr',
                    'label': 'QR',
                    'payload': qr_text,
                    'confidence': 1.0,
                    'bbox': [round(v, 4) for v in bbox_norm],
                })
                det_idx += 1
                hud_lines.append(f'QR: {qr_text}')

        # 2. AprilTag (36h11)
        if self.flags_['enable_apriltag'] and self.aruco_detector_ is not None:
            corners, ids, _ = self.aruco_detector_.detectMarkers(frame)
            if ids is not None:
                for tag_id, c in zip(ids.flatten(), corners):
                    p = c.reshape(-1, 2)
                    x1, y1 = float(p[:, 0].min()), float(p[:, 1].min())
                    x2, y2 = float(p[:, 0].max()), float(p[:, 1].max())
                    detections.append({
                        'id': f'tag_{tag_id}_{det_idx}',
                        'model': 'apriltag',
                        'label': f'AprilTag #{int(tag_id)}',
                        'payload': str(int(tag_id)),
                        'confidence': 1.0,
                        'bbox': [round(x1 / W, 4), round(y1 / H, 4), round((x2 - x1) / W, 4), round((y2 - y1) / H, 4)],
                    })
                    det_idx += 1
                    hud_lines.append(f'AprilTag: {int(tag_id)}')
                    if annotated is not None:
                        cv2.polylines(annotated, [p.astype(int)], True, (255, 200, 0), 2)

        # 3. Stage-1 YOLO + Stage-2 Box-Cropped ViTs
        yolo_active = self.flags_['enable_yolo'] and self.yolo_model_ is not None
        if yolo_active:
            results = self.yolo_model_.predict(frame, conf=self.yolo_conf_, imgsz=640, verbose=False)
            for r in results:
                for box in r.boxes:
                    cls_id = int(box.cls[0])
                    conf = float(box.conf[0])
                    label = str(r.names.get(cls_id, cls_id))
                    x1, y1, x2, y2 = [int(v) for v in box.xyxy[0].tolist()]
                    bbox_norm = [
                        round(max(0.0, x1 / W), 4),
                        round(max(0.0, y1 / H), 4),
                        round(min(1.0, (x2 - x1) / W), 4),
                        round(min(1.0, (y2 - y1) / H), 4),
                    ]

                    box_color = (0, 220, 0)
                    display_label = label
                    display_conf = conf
                    payload = None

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
                                box_color = trig_color
                                display_label = vit_key.upper()
                                payload = sub_label
                                display_conf = sub_conf
                                hud_lines.append(f'{vit_key.upper()}: {sub_label} ({sub_conf * 100:.0f}%)')

                    detections.append({
                        'id': f'det_{det_idx}',
                        'model': 'yolo',
                        'label': display_label,
                        'confidence': round(display_conf, 4),
                        'payload': payload,
                        'bbox': bbox_norm,
                    })
                    det_idx += 1

                    if annotated is not None:
                        txt = f'{display_label}: {payload} ({display_conf*100:.0f}%)' if payload else f'{label} {conf:.2f}'
                        cv2.rectangle(annotated, (x1, y1), (x2, y2), box_color, 2)
                        cv2.putText(annotated, txt, (x1, max(20, y1 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, box_color, 2)
        else:
            # Standalone ViT fallback when YOLO is OFF (centered square crop)
            crop = _center_square_crop(frame)
            for key, flag_name in (
                ('acuity', 'enable_acuity_vit'),
                ('hazmat', 'enable_hazmat_vit'),
                ('gauge', 'enable_gauge_vit'),
            ):
                model = self.vit_models_.get(key)
                if self.flags_[flag_name] and model is not None:
                    res = model.predict_detailed(crop)
                    sub_label, sub_conf = str(res['label']), float(res['conf'])
                    detections.append({
                        'id': f'{key}_{det_idx}',
                        'model': f'{key}_vit',
                        'label': key.upper(),
                        'payload': sub_label,
                        'confidence': round(sub_conf, 4),
                        'bbox': [0.25, 0.15, 0.50, 0.70],
                    })
                    det_idx += 1
                    hud_lines.append(f'{key}_vit: {sub_label} ({sub_conf:.2f})')

        elapsed_ms = (time.monotonic() - t_start) * 1000.0
        out = String()
        out.data = json.dumps({'detections': detections, 'inference_ms': round(elapsed_ms, 1),
                               'image_width': W, 'image_height': H})
        self.det_pub_.publish(out)

        if annotated is not None:
            for idx, line in enumerate(hud_lines):
                cv2.putText(annotated, line, (12, 26 + idx * 24), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2)
            self.img_pub_.publish(_bgr_to_ros_image(annotated, header))


def main(args=None):
    rclpy.init(args=args)
    node = MaqVisionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
