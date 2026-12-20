"""Lightweight ONNX Runtime wrapper for Stage-2 ViT models (Hazmat, Acuity, Gauge)."""

import json
import math
from pathlib import Path
from typing import Any, Dict, Optional, Tuple

import cv2
import numpy as np
import onnxruntime as ort


IMAGENET_MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
IMAGENET_STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)


def _softmax(x: np.ndarray) -> np.ndarray:
    e = np.exp(x - np.max(x))
    return e / np.sum(e)


class ViTClassifier:
    """Runs inference on exported Stage-2 ViT .onnx models:
    - hazmat: 1 output  (logits)
    - acuity: 3 outputs (target_logits, color_logits, gap_logits)
    - gauge:  3 outputs (kp_xy, angle_sc, frac)
    """

    def __init__(
        self,
        onnx_path: str,
        labels_path: Optional[str] = None,
        task: Optional[str] = None,
        input_size: int = 224,
    ):
        self.onnx_path = Path(onnx_path)
        if not self.onnx_path.exists():
            raise FileNotFoundError(f"ONNX model not found: {self.onnx_path}")

        sess_opts = ort.SessionOptions()
        sess_opts.intra_op_num_threads = 4
        sess_opts.inter_op_num_threads = 1
        providers = ['CUDAExecutionProvider', 'CPUExecutionProvider']
        self.session = ort.InferenceSession(str(self.onnx_path), sess_options=sess_opts, providers=providers)
        self.input_name = self.session.get_inputs()[0].name
        self.output_names = [o.name for o in self.session.get_outputs()]
        self.input_size = input_size

        self.meta: Dict[str, Any] = {}
        self.classes: Optional[list] = None
        self.ring_colors: Optional[list] = None
        self.gap_dirs: Optional[list] = None

        if labels_path and Path(labels_path).exists():
            with open(labels_path, 'r', encoding='utf-8') as f:
                data = json.load(f)
            if isinstance(data, list):
                self.classes = [str(x) for x in data]
            elif isinstance(data, dict):
                self.meta = data
                if 'classes' in data and isinstance(data['classes'], list):
                    self.classes = [str(x) for x in data['classes']]
                else:
                    # Fallback for {"0": "cls0", ...}
                    self.classes = [str(data[k]) for k in sorted(data.keys(), key=lambda x: int(x) if str(x).isdigit() else str(x))]
                if isinstance(data.get('ring_colors'), list):
                    self.ring_colors = [str(x) for x in data['ring_colors']]
                if isinstance(data.get('gap_dirs'), list):
                    self.gap_dirs = [str(x) for x in data['gap_dirs']]
                if 'img_size' in data:
                    self.input_size = int(data['img_size'])

        # Auto-detect task from output names or explicit argument
        if task is not None:
            self.task = task
        elif 'frac' in self.output_names or 'angle_sc' in self.output_names:
            self.task = 'gauge'
        elif 'target_logits' in self.output_names or len(self.output_names) == 3:
            self.task = 'acuity'
        else:
            self.task = 'hazmat'

    def preprocess(self, bgr_crop: np.ndarray) -> np.ndarray:
        rgb = cv2.cvtColor(bgr_crop, cv2.COLOR_BGR2RGB)
        resized = cv2.resize(rgb, (self.input_size, self.input_size), interpolation=cv2.INTER_AREA)
        img = resized.astype(np.float32) / 255.0
        img = (img - IMAGENET_MEAN) / IMAGENET_STD
        img = np.transpose(img, (2, 0, 1))  # HWC -> CHW
        return np.expand_dims(img, axis=0)  # NCHW

    def predict_detailed(self, bgr_crop: np.ndarray) -> Dict[str, Any]:
        tensor = self.preprocess(bgr_crop)
        outputs = self.session.run(None, {self.input_name: tensor})

        if self.task == 'gauge':
            # outputs: [kp_xy (1,K,2), angle_sc (1,2), frac (1,)]
            angle_sc = np.asarray(outputs[1]).reshape(-1)
            frac = float(np.asarray(outputs[2]).reshape(-1)[0])
            reading_pct = max(0.0, min(100.0, frac * 100.0))
            angle_deg = (math.degrees(math.atan2(float(angle_sc[0]), float(angle_sc[1]))) + 360.0) % 360.0
            label = f"{reading_pct:.1f}% ({angle_deg:.0f} deg)"
            return {
                'label': label,
                'conf': 1.0,
                'reading_pct': round(reading_pct, 2),
                'angle_deg': round(angle_deg, 1),
            }

        if self.task == 'acuity' and len(outputs) >= 3:
            t_probs = _softmax(np.asarray(outputs[0])[0])
            c_probs = _softmax(np.asarray(outputs[1])[0])
            g_probs = _softmax(np.asarray(outputs[2])[0])
            t_idx = int(np.argmax(t_probs))
            c_idx = int(np.argmax(c_probs))
            g_idx = int(np.argmax(g_probs))
            target = self.classes[t_idx] if self.classes and t_idx < len(self.classes) else str(t_idx)
            color = self.ring_colors[c_idx] if self.ring_colors and c_idx < len(self.ring_colors) else str(c_idx)
            gap = self.gap_dirs[g_idx] if self.gap_dirs and g_idx < len(self.gap_dirs) else str(g_idx)
            conf = float(t_probs[t_idx])
            return {
                'label': f"{target} [{color},{gap}]",
                'target': target,
                'color': color,
                'gap': gap,
                'conf': conf,
            }

        # Standard single-head classification (hazmat)
        probs = _softmax(np.asarray(outputs[0])[0])
        idx = int(np.argmax(probs))
        conf = float(probs[idx])
        label = self.classes[idx] if self.classes and idx < len(self.classes) else str(idx)
        return {'label': label, 'conf': conf}

    def predict(self, bgr_crop: np.ndarray) -> Tuple[str, float]:
        res = self.predict_detailed(bgr_crop)
        return str(res['label']), float(res['conf'])
