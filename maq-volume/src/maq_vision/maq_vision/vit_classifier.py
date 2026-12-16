"""Lightweight ONNX Runtime wrapper for the trained ViT classifiers."""

import json
from pathlib import Path
from typing import Optional, Tuple

import cv2
import numpy as np
import onnxruntime as ort


IMAGENET_MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
IMAGENET_STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)


class ViTClassifier:
    """Runs inference on an exported ViT .onnx model (e.g. acuity, hazmat, gauge)."""

    def __init__(self, onnx_path: str, labels_path: Optional[str] = None, input_size: int = 224):
        self.onnx_path = Path(onnx_path)
        if not self.onnx_path.exists():
            raise FileNotFoundError(f"ONNX model not found: {self.onnx_path}")

        providers = ['CUDAExecutionProvider', 'CPUExecutionProvider']
        self.session = ort.InferenceSession(str(self.onnx_path), providers=providers)
        self.input_name = self.session.get_inputs()[0].name
        self.input_size = input_size

        self.labels = None
        if labels_path and Path(labels_path).exists():
            with open(labels_path, 'r', encoding='utf-8') as f:
                self.labels = json.load(f)

    def preprocess(self, bgr_crop: np.ndarray) -> np.ndarray:
        rgb = cv2.cvtColor(bgr_crop, cv2.COLOR_BGR2RGB)
        resized = cv2.resize(rgb, (self.input_size, self.input_size), interpolation=cv2.INTER_LINEAR)
        img = resized.astype(np.float32) / 255.0
        img = (img - IMAGENET_MEAN) / IMAGENET_STD
        img = np.transpose(img, (2, 0, 1))  # HWC -> CHW
        return np.expand_dims(img, axis=0)  # NCHW

    def predict(self, bgr_crop: np.ndarray) -> Tuple[str, float]:
        tensor = self.preprocess(bgr_crop)
        logits = self.session.run(None, {self.input_name: tensor})[0][0]
        exp = np.exp(logits - np.max(logits))
        probs = exp / np.sum(exp)
        idx = int(np.argmax(probs))
        conf = float(probs[idx])

        if isinstance(self.labels, list) and idx < len(self.labels):
            label = str(self.labels[idx])
        elif isinstance(self.labels, dict):
            label = str(self.labels.get(str(idx), self.labels.get(idx, idx)))
        else:
            label = str(idx)
        return label, conf
