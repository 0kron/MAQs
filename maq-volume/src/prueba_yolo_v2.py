#!/usr/bin/env python3
"""
Unitree Go2 EDU Onboard Perception Node v2
TensorRT 8.5 FP16 (YOLO11n) + Multi-Pass QR Reader + AprilTag 36h11 + MJPEG Web Viewer + ROS 2 Foxy.

Zero PyTorch / zero Ultralytics / zero cv_bridge dependencies on the Jetson.

Run on the Go2 Jetson (unitree@192.168.123.18):
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    python3 ~/prueba_yolo_v2.py --engine $HOME/yolo11n_robocup_v1.engine

Open in your laptop browser:
    http://192.168.123.18:8080
"""

import argparse
import ctypes
from http.server import BaseHTTPRequestHandler, HTTPServer
import json
import os
from socketserver import ThreadingMixIn
import threading
import time
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np
import tensorrt as trt

# Optional ROS 2 Foxy publishing
try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
    from sensor_msgs.msg import CompressedImage, Image
    from std_msgs.msg import String

    HAS_ROS2 = True
except Exception:
    HAS_ROS2 = False


CLASS_NAMES = [
    "fire_extinguisher",
    "gas_cylinder",
    "hard_hat",
    "victim_doll",
    "backpack",
    "cardboard_box",
    "door_handle",
    "hazmat_label",
    "valve",
    "pressure_gauge",
]

PALETTE = [
    (0, 255, 0),
    (255, 165, 0),
    (0, 255, 255),
    (255, 0, 255),
    (80, 80, 255),
    (80, 255, 160),
    (255, 255, 0),
    (255, 120, 160),
    (0, 140, 255),
    (180, 255, 80),
]

CUDA_MEMCPY_HOST_TO_DEVICE = 1
CUDA_MEMCPY_DEVICE_TO_HOST = 2


class CudaRT:
    """Minimal ctypes wrapper around libcudart.so (no pycuda install needed)."""

    def __init__(self, lib_path: str = "/usr/local/cuda/lib64/libcudart.so"):
        self.lib = ctypes.CDLL(lib_path)
        self.lib.cudaMalloc.argtypes = [ctypes.POINTER(ctypes.c_void_p), ctypes.c_size_t]
        self.lib.cudaMalloc.restype = ctypes.c_int
        self.lib.cudaFree.argtypes = [ctypes.c_void_p]
        self.lib.cudaFree.restype = ctypes.c_int
        self.lib.cudaMemcpyAsync.argtypes = [
            ctypes.c_void_p,
            ctypes.c_void_p,
            ctypes.c_size_t,
            ctypes.c_int,
            ctypes.c_void_p,
        ]
        self.lib.cudaMemcpyAsync.restype = ctypes.c_int
        self.lib.cudaStreamCreate.argtypes = [ctypes.POINTER(ctypes.c_void_p)]
        self.lib.cudaStreamCreate.restype = ctypes.c_int
        self.lib.cudaStreamSynchronize.argtypes = [ctypes.c_void_p]
        self.lib.cudaStreamSynchronize.restype = ctypes.c_int
        self.lib.cudaStreamDestroy.argtypes = [ctypes.c_void_p]
        self.lib.cudaStreamDestroy.restype = ctypes.c_int

    def _check(self, err: int, fn: str) -> None:
        if err != 0:
            raise RuntimeError(f"CUDA error {err} in {fn}")

    def malloc(self, nbytes: int) -> ctypes.c_void_p:
        ptr = ctypes.c_void_p()
        self._check(self.lib.cudaMalloc(ctypes.byref(ptr), nbytes), "cudaMalloc")
        return ptr

    def free(self, ptr: ctypes.c_void_p) -> None:
        if ptr and ptr.value:
            self.lib.cudaFree(ptr)

    def create_stream(self) -> ctypes.c_void_p:
        stream = ctypes.c_void_p()
        self._check(self.lib.cudaStreamCreate(ctypes.byref(stream)), "cudaStreamCreate")
        return stream

    def sync_stream(self, stream: ctypes.c_void_p) -> None:
        self._check(self.lib.cudaStreamSynchronize(stream), "cudaStreamSynchronize")

    def destroy_stream(self, stream: ctypes.c_void_p) -> None:
        if stream and stream.value:
            self.lib.cudaStreamDestroy(stream)

    def memcpy_htod_async(self, dst_dev: ctypes.c_void_p, src_np: np.ndarray, stream: ctypes.c_void_p) -> None:
        self._check(
            self.lib.cudaMemcpyAsync(
                dst_dev,
                src_np.ctypes.data_as(ctypes.c_void_p),
                src_np.nbytes,
                CUDA_MEMCPY_HOST_TO_DEVICE,
                stream,
            ),
            "cudaMemcpyAsync(H2D)",
        )

    def memcpy_dtoh_async(self, dst_np: np.ndarray, src_dev: ctypes.c_void_p, stream: ctypes.c_void_p) -> None:
        self._check(
            self.lib.cudaMemcpyAsync(
                dst_np.ctypes.data_as(ctypes.c_void_p),
                src_dev,
                dst_np.nbytes,
                CUDA_MEMCPY_DEVICE_TO_HOST,
                stream,
            ),
            "cudaMemcpyAsync(D2H)",
        )


def letterbox(img: np.ndarray, new_shape: int = 640) -> Tuple[np.ndarray, float, Tuple[int, int]]:
    h, w = img.shape[:2]
    scale = min(new_shape / h, new_shape / w)
    nw, nh = int(round(w * scale)), int(round(h * scale))
    resized = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
    pad_w = (new_shape - nw) // 2
    pad_h = (new_shape - nh) // 2
    canvas = np.full((new_shape, new_shape, 3), 114, dtype=np.uint8)
    canvas[pad_h : pad_h + nh, pad_w : pad_w + nw] = resized
    return canvas, scale, (pad_w, pad_h)


class YOLO11TensorRT:
    """TensorRT 8.5 inference wrapper for YOLO11 engine (output shape [1, 4+nc, N])."""

    def __init__(self, engine_path: str, imgsz: int = 640, conf_thresh: float = 0.40, iou_thresh: float = 0.45):
        self.imgsz = imgsz
        self.conf_thresh = conf_thresh
        self.iou_thresh = iou_thresh
        self.cuda = CudaRT()
        self.stream = self.cuda.create_stream()

        logger = trt.Logger(trt.Logger.WARNING)
        with open(engine_path, "rb") as f, trt.Runtime(logger) as runtime:
            self.engine = runtime.deserialize_cuda_engine(f.read())
        if self.engine is None:
            raise RuntimeError(f"Failed to load TensorRT engine: {engine_path}")

        self.context = self.engine.create_execution_context()
        self.bindings = [0] * self.engine.num_bindings
        self.dev_ptrs = []

        for i in range(self.engine.num_bindings):
            shape = tuple(self.engine.get_binding_shape(i))
            dtype = trt.nptype(self.engine.get_binding_dtype(i))
            host_buf = np.empty(shape, dtype=dtype)
            dev_ptr = self.cuda.malloc(host_buf.nbytes)
            self.bindings[i] = int(dev_ptr.value)
            self.dev_ptrs.append(dev_ptr)
            if self.engine.binding_is_input(i):
                self.in_host = host_buf
                self.in_dev = dev_ptr
            else:
                self.out_host = host_buf
                self.out_dev = dev_ptr

        print(f"[TRT] Loaded {engine_path} | input={self.in_host.shape} output={self.out_host.shape}")

    def infer(self, frame_bgr: np.ndarray) -> List[dict]:
        h0, w0 = frame_bgr.shape[:2]
        img, scale, (pad_w, pad_h) = letterbox(frame_bgr, self.imgsz)
        rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
        chw = np.transpose(rgb, (2, 0, 1)).astype(self.in_host.dtype) / 255.0
        np.copyto(self.in_host, chw[None, ...])

        self.cuda.memcpy_htod_async(self.in_dev, self.in_host, self.stream)
        self.context.execute_async_v2(bindings=self.bindings, stream_handle=int(self.stream.value))
        self.cuda.memcpy_dtoh_async(self.out_host, self.out_dev, self.stream)
        self.cuda.sync_stream(self.stream)

        preds = self.out_host[0].T
        boxes_xywh = preds[:, :4]
        scores_all = preds[:, 4:]
        class_ids = np.argmax(scores_all, axis=1)
        scores = scores_all[np.arange(len(preds)), class_ids]

        mask = scores >= self.conf_thresh
        if not np.any(mask):
            return []

        boxes_xywh = boxes_xywh[mask]
        scores = scores[mask]
        class_ids = class_ids[mask]

        x1 = (boxes_xywh[:, 0] - boxes_xywh[:, 2] / 2.0 - pad_w) / scale
        y1 = (boxes_xywh[:, 1] - boxes_xywh[:, 3] / 2.0 - pad_h) / scale
        bw = boxes_xywh[:, 2] / scale
        bh = boxes_xywh[:, 3] / scale

        x1 = np.clip(x1, 0, w0 - 1)
        y1 = np.clip(y1, 0, h0 - 1)
        bw = np.clip(bw, 1, w0 - x1)
        bh = np.clip(bh, 1, h0 - y1)

        nms_boxes = [[int(a), int(b), int(c), int(d)] for a, b, c, d in zip(x1, y1, bw, bh)]
        keep = cv2.dnn.NMSBoxes(nms_boxes, scores.tolist(), self.conf_thresh, self.iou_thresh)

        detections = []
        if len(keep) > 0:
            for idx in np.array(keep).flatten():
                bx, by, bw_i, bh_i = nms_boxes[idx]
                cid = int(class_ids[idx])
                cname = CLASS_NAMES[cid] if cid < len(CLASS_NAMES) else str(cid)
                detections.append(
                    {
                        "class_id": cid,
                        "class": cname,
                        "conf": round(float(scores[idx]), 3),
                        "bbox": [bx, by, bx + bw_i, by + bh_i],
                    }
                )
        return detections

    def close(self) -> None:
        for ptr in self.dev_ptrs:
            self.cuda.free(ptr)
        self.cuda.destroy_stream(self.stream)


class ZBarQRDecoder:
    """Zero-dependency ctypes wrapper around /lib/aarch64-linux-gnu/libzbar.so.0."""

    ZBAR_NONE = 0
    ZBAR_QRCODE = 64
    ZBAR_CFG_ENABLE = 0
    FOURCC_Y800 = int.from_bytes(b"Y800", "little")

    def __init__(self):
        self.lib = ctypes.CDLL("libzbar.so.0")
        self.lib.zbar_image_scanner_create.restype = ctypes.c_void_p
        self.lib.zbar_image_scanner_destroy.argtypes = [ctypes.c_void_p]
        self.lib.zbar_image_scanner_set_config.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_int]
        self.lib.zbar_image_scanner_set_config.restype = ctypes.c_int

        self.lib.zbar_image_create.restype = ctypes.c_void_p
        self.lib.zbar_image_destroy.argtypes = [ctypes.c_void_p]
        self.lib.zbar_image_set_format.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
        self.lib.zbar_image_set_size.argtypes = [ctypes.c_void_p, ctypes.c_uint, ctypes.c_uint]
        self.lib.zbar_image_set_data.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_ulong, ctypes.c_void_p]

        self.lib.zbar_scan_image.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
        self.lib.zbar_scan_image.restype = ctypes.c_int
        self.lib.zbar_image_first_symbol.argtypes = [ctypes.c_void_p]
        self.lib.zbar_image_first_symbol.restype = ctypes.c_void_p
        self.lib.zbar_symbol_next.argtypes = [ctypes.c_void_p]
        self.lib.zbar_symbol_next.restype = ctypes.c_void_p
        self.lib.zbar_symbol_get_data.argtypes = [ctypes.c_void_p]
        self.lib.zbar_symbol_get_data.restype = ctypes.c_char_p
        self.lib.zbar_symbol_get_loc_size.argtypes = [ctypes.c_void_p]
        self.lib.zbar_symbol_get_loc_size.restype = ctypes.c_uint
        self.lib.zbar_symbol_get_loc_x.argtypes = [ctypes.c_void_p, ctypes.c_uint]
        self.lib.zbar_symbol_get_loc_x.restype = ctypes.c_int
        self.lib.zbar_symbol_get_loc_y.argtypes = [ctypes.c_void_p, ctypes.c_uint]
        self.lib.zbar_symbol_get_loc_y.restype = ctypes.c_int

        self.scanner = self.lib.zbar_image_scanner_create()
        # Disable all 1D barcodes and enable only QR codes for max speed
        self.lib.zbar_image_scanner_set_config(self.scanner, self.ZBAR_NONE, self.ZBAR_CFG_ENABLE, 0)
        self.lib.zbar_image_scanner_set_config(self.scanner, self.ZBAR_QRCODE, self.ZBAR_CFG_ENABLE, 1)

    def decode(self, gray: np.ndarray) -> Tuple[str, Optional[np.ndarray]]:
        buf = np.ascontiguousarray(gray, dtype=np.uint8)
        h, w = buf.shape[:2]
        zimg = self.lib.zbar_image_create()
        try:
            self.lib.zbar_image_set_format(zimg, self.FOURCC_Y800)
            self.lib.zbar_image_set_size(zimg, w, h)
            self.lib.zbar_image_set_data(zimg, buf.ctypes.data_as(ctypes.c_void_p), buf.nbytes, None)
            n = self.lib.zbar_scan_image(self.scanner, zimg)
            if n <= 0:
                return "", None
            sym = self.lib.zbar_image_first_symbol(zimg)
            while sym:
                raw = self.lib.zbar_symbol_get_data(sym)
                if raw:
                    text = raw.decode("utf-8", errors="replace")
                    loc_n = self.lib.zbar_symbol_get_loc_size(sym)
                    pts = None
                    if loc_n >= 4:
                        pts = np.array(
                            [[self.lib.zbar_symbol_get_loc_x(sym, i), self.lib.zbar_symbol_get_loc_y(sym, i)]
                             for i in range(loc_n)],
                            dtype=np.int32,
                        )
                    return text, pts
                sym = self.lib.zbar_symbol_next(sym)
            return "", None
        finally:
            self.lib.zbar_image_destroy(zimg)

    def close(self) -> None:
        if self.scanner:
            self.lib.zbar_image_scanner_destroy(self.scanner)
            self.scanner = None


class MarkerWorker:
    """
    Background thread for QR (libzbar.so.0 via ctypes, handles ECI/glare/tilted QR codes)
    + AprilTag 36h11. Never blocks YOLO FPS and holds decoded QR results on screen.
    """

    def __init__(self, qr_hold_sec: float = 2.5):
        self.qr_hold_sec = qr_hold_sec
        self.zbar: Optional[ZBarQRDecoder] = None
        try:
            self.zbar = ZBarQRDecoder()
            print("[QR] Using libzbar.so.0 (C ctypes decoder)")
        except Exception as e:
            print(f"[QR] libzbar unavailable ({e}); falling back to OpenCV QRCodeDetector")
        self.qr_detector = cv2.QRCodeDetector()
        self.clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))

        # Optional AprilTag 36h11 via cv2.aruco (OpenCV 4.2+ contrib)
        self.aruco = getattr(cv2, "aruco", None)
        self.april_dict = None
        self.april_detector = None
        self.april_params = None
        if self.aruco is not None and hasattr(self.aruco, "DICT_APRILTAG_36h11"):
            self.april_dict = self.aruco.getPredefinedDictionary(self.aruco.DICT_APRILTAG_36h11)
            if hasattr(self.aruco, "ArucoDetector"):
                self.april_detector = self.aruco.ArucoDetector(self.april_dict, self.aruco.DetectorParameters())
            else:
                self.april_params = self.aruco.DetectorParameters_create()
            print("[TAG] AprilTag 36h11 enabled")
        else:
            print("[TAG] OpenCV aruco AprilTag not available on this build (QR still active)")

        self._lock = threading.Lock()
        self._pending_frame: Optional[np.ndarray] = None
        self._event = threading.Event()
        self._stop = False

        # Latest results
        self._qr_text = ""
        self._qr_points: Optional[np.ndarray] = None
        self._qr_until = 0.0
        self._april_tags: List[Tuple[int, np.ndarray]] = []
        self._april_until = 0.0

        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def submit(self, frame_bgr: np.ndarray) -> None:
        if not self._event.is_set():
            with self._lock:
                self._pending_frame = frame_bgr.copy()
            self._event.set()

    def get_state(self) -> Tuple[str, Optional[np.ndarray], List[Tuple[int, np.ndarray]]]:
        now = time.monotonic()
        with self._lock:
            qr_text = self._qr_text if now <= self._qr_until else ""
            qr_pts = self._qr_points if now <= self._qr_until else None
            tags = list(self._april_tags) if now <= self._april_until else []
        return qr_text, qr_pts, tags

    def _try_qr_single(self, img: np.ndarray, scale_x: float, scale_y: float, ox: int = 0, oy: int = 0):
        try:
            text, pts, _ = self.qr_detector.detectAndDecode(img)
            if text and pts is not None:
                pts_arr = np.array(pts, dtype=np.float32).reshape((-1, 2))
                pts_arr[:, 0] = pts_arr[:, 0] * scale_x + ox
                pts_arr[:, 1] = pts_arr[:, 1] * scale_y + oy
                return text, pts_arr.astype(np.int32)
        except cv2.error:
            pass
        return "", None

    def _detect_qr(self, gray: np.ndarray) -> Tuple[str, Optional[np.ndarray]]:
        # Primary: libzbar.so.0 (blazing fast, handles ECI headers, glare, small/tilted QR codes)
        if self.zbar is not None:
            text, pts = self.zbar.decode(gray)
            if text:
                return text, pts
            # Second pass with CLAHE contrast for dim/glare-washed scenes
            text, pts = self.zbar.decode(self.clahe.apply(gray))
            if text:
                return text, pts
            return "", None

        h, w = gray.shape[:2]

        # Pass 1: 640x360 grayscale (fast, best for close/medium QR codes in OpenCV 4.2)
        small = cv2.resize(gray, (640, 360), interpolation=cv2.INTER_AREA)
        text, pts = self._try_qr_single(small, w / 640.0, h / 360.0)
        if text:
            return text, pts

        # Pass 2: CLAHE contrast-enhanced 640x360 (handles dim or glare-washed QR codes)
        enh = self.clahe.apply(small)
        text, pts = self._try_qr_single(enh, w / 640.0, h / 360.0)
        if text:
            return text, pts

        # Pass 3: Full-res center crop (catches small / distant QR codes)
        x0, y0 = w // 4, h // 4
        crop = gray[y0 : y0 + h // 2, x0 : x0 + w // 2]
        text, pts = self._try_qr_single(crop, 1.0, 1.0, ox=x0, oy=y0)
        if text:
            return text, pts

        # Pass 4: CLAHE full-res center crop
        text, pts = self._try_qr_single(self.clahe.apply(crop), 1.0, 1.0, ox=x0, oy=y0)
        if text:
            return text, pts

        return "", None

    def _detect_apriltags(self, gray: np.ndarray) -> List[Tuple[int, np.ndarray]]:
        if self.april_dict is None:
            return []
        try:
            if self.april_detector is not None:
                corners, ids, _ = self.april_detector.detectMarkers(gray)
            else:
                corners, ids, _ = self.aruco.detectMarkers(gray, self.april_dict, parameters=self.april_params)
            if ids is None:
                return []
            return [(int(tid), c.reshape((-1, 2)).astype(np.int32)) for tid, c in zip(ids.flatten(), corners)]
        except cv2.error:
            return []

    def _loop(self) -> None:
        last_printed_qr = ""
        while not self._stop:
            if not self._event.wait(timeout=0.5):
                continue
            with self._lock:
                frame = self._pending_frame
                self._pending_frame = None
            self._event.clear()
            if frame is None:
                continue

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            qr_text, qr_pts = self._detect_qr(gray)
            tags = self._detect_apriltags(gray)
            now = time.monotonic()

            with self._lock:
                if qr_text:
                    self._qr_text = qr_text
                    self._qr_points = qr_pts
                    self._qr_until = now + self.qr_hold_sec
                    if qr_text != last_printed_qr:
                        print(f"[QR] Decoded: {qr_text}")
                        last_printed_qr = qr_text
                if tags:
                    self._april_tags = tags
                    self._april_until = now + 1.0

    def close(self) -> None:
        self._stop = True
        self._event.set()
        if self.zbar is not None:
            self.zbar.close()


def open_go2_camera(iface: str = "eth0", use_hw_decode: bool = False) -> cv2.VideoCapture:
    decoder = "nvv4l2decoder ! nvvidconv" if use_hw_decode else "avdec_h264 ! videoconvert"
    pipeline = (
        f"udpsrc address=230.1.1.1 port=1720 multicast-iface={iface} ! "
        f"application/x-rtp, media=video, encoding-name=H264 ! "
        f"rtph264depay ! h264parse ! {decoder} ! "
        f"video/x-raw, width=1280, height=720, format=BGR ! "
        f"appsink drop=1 max-buffers=1 sync=false"
    )
    print(f"[CAM] Opening GStreamer pipeline on iface={iface}...")
    return cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)


def draw_overlay(
    frame: np.ndarray,
    detections: List[dict],
    fps: float,
    qr_text: str,
    qr_pts: Optional[np.ndarray],
    april_tags: List[Tuple[int, np.ndarray]],
) -> np.ndarray:
    out = frame.copy()

    # YOLO boxes
    for det in detections:
        x1, y1, x2, y2 = det["bbox"]
        color = PALETTE[det["class_id"] % len(PALETTE)]
        cv2.rectangle(out, (x1, y1), (x2, y2), color, 2)
        label = f"{det['class']} {det['conf']:.2f}"
        cv2.putText(out, label, (x1, max(22, y1 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.65, color, 2)

    # QR box + banner
    if qr_pts is not None:
        cv2.polylines(out, [qr_pts.reshape((-1, 1, 2))], True, (0, 255, 0), 3)
    qr_banner = f"QR: {qr_text[:70]}" if qr_text else "QR: searching..."
    qr_color = (0, 255, 0) if qr_text else (180, 180, 180)

    # AprilTags
    for tid, pts in april_tags:
        cv2.polylines(out, [pts.reshape((-1, 1, 2))], True, (255, 0, 255), 3)
        x, y = int(pts[0][0]), int(pts[0][1])
        cv2.putText(out, f"AprilTag: {tid}", (x, max(24, y - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 0, 255), 2)

    cv2.putText(out, f"FPS: {fps:.1f}", (12, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2)
    cv2.putText(out, qr_banner, (12, 66), cv2.FONT_HERSHEY_SIMPLEX, 0.7, qr_color, 2)
    return out


class _ThreadedHTTPServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


class MJPEGStreamer:
    """Zero-dependency MJPEG web viewer with 1-click raw snapshot button for v2 dataset capture."""

    def __init__(self, port: int = 8080, snap_dir: str = os.path.expanduser("~/go2_snapshots")):
        self.port = port
        self.snap_dir = snap_dir
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._jpeg: Optional[bytes] = None
        self._raw_frame: Optional[np.ndarray] = None
        self._clients = 0

        streamer = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, format, *args):
                return

            def do_GET(self):
                if self.path in ("/", "/index.html"):
                    html = (
                        b"<html><head><title>Go2 YOLO11n v2</title></head>"
                        b"<body style='margin:0;background:#111;color:#eee;font-family:sans-serif;display:flex;flex-direction:column;align-items:center;height:100vh'>"
                        b"<div style='padding:8px;display:flex;gap:12px;align-items:center'>"
                        b"<b>Go2 EDU YOLO11n + QR + AprilTag</b>"
                        b"<button onclick=\"fetch('/snapshot').then(r=>r.text()).then(t=>document.getElementById('st').innerText=t)\" "
                        b"style='padding:6px 12px;cursor:pointer;background:#22c55e;border:none;border-radius:4px;font-weight:bold'>Save Raw Frame (v2)</button>"
                        b"<span id='st' style='font-size:13px;color:#9ca3af'></span>"
                        b"</div>"
                        b"<img src='/video' style='max-width:100%;max-height:calc(100vh - 50px);object-fit:contain'/>"
                        b"</body></html>"
                    )
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html")
                    self.send_header("Content-Length", str(len(html)))
                    self.end_headers()
                    self.wfile.write(html)
                    return

                if self.path == "/snapshot":
                    with streamer._lock:
                        raw = None if streamer._raw_frame is None else streamer._raw_frame.copy()
                    if raw is None:
                        msg = b"No frame yet"
                    else:
                        os.makedirs(streamer.snap_dir, exist_ok=True)
                        fname = f"go2_{int(time.time() * 1000)}.jpg"
                        fpath = os.path.join(streamer.snap_dir, fname)
                        cv2.imwrite(fpath, raw)
                        msg = f"Saved ~/go2_snapshots/{fname}".encode()
                    self.send_response(200)
                    self.send_header("Content-Type", "text/plain")
                    self.send_header("Content-Length", str(len(msg)))
                    self.end_headers()
                    self.wfile.write(msg)
                    return

                if self.path == "/video":
                    self.send_response(200)
                    self.send_header("Age", "0")
                    self.send_header("Cache-Control", "no-cache, private")
                    self.send_header("Pragma", "no-cache")
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.end_headers()
                    with streamer._lock:
                        streamer._clients += 1
                    try:
                        while True:
                            with streamer._cond:
                                streamer._cond.wait(timeout=1.0)
                                frame_bytes = streamer._jpeg
                            if not frame_bytes:
                                continue
                            self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n")
                            self.wfile.write(f"Content-Length: {len(frame_bytes)}\r\n\r\n".encode())
                            self.wfile.write(frame_bytes)
                            self.wfile.write(b"\r\n")
                    except (BrokenPipeError, ConnectionResetError):
                        pass
                    finally:
                        with streamer._lock:
                            streamer._clients = max(0, streamer._clients - 1)
                    return

                self.send_error(404)

        self._server = _ThreadedHTTPServer(("0.0.0.0", port), Handler)
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)
        self._thread.start()
        print(f"[WEB] Live viewer at http://192.168.123.18:{port}")

    @property
    def has_clients(self) -> bool:
        return self._clients > 0

    def update(self, jpeg_bytes: bytes, raw_frame: np.ndarray) -> None:
        with self._cond:
            self._jpeg = jpeg_bytes
            self._raw_frame = raw_frame
            self._cond.notify_all()

    def close(self) -> None:
        self._server.shutdown()
        self._server.server_close()


def main() -> None:
    parser = argparse.ArgumentParser(description="Unitree Go2 EDU TensorRT YOLO11n + QR + AprilTag (v2)")
    parser.add_argument("--engine", type=str, default=os.path.expanduser("~/yolo11n_robocup_v1.engine"))
    parser.add_argument("--iface", type=str, default="eth0", help="Multicast interface (default: eth0)")
    parser.add_argument("--conf", type=float, default=0.40, help="YOLO confidence threshold")
    parser.add_argument("--qr-hold", type=float, default=2.5, help="Seconds to hold decoded QR text on screen")
    parser.add_argument("--show", action="store_true", help="Show OpenCV window (NoMachine/display)")
    parser.add_argument("--hw-decode", action="store_true", help="Use Jetson nvv4l2decoder")
    parser.add_argument("--no-ros", action="store_true", help="Disable ROS 2 publishing")
    parser.add_argument("--publish-image", action="store_true", help="Publish /vision/annotated/compressed")
    parser.add_argument("--publish-raw", action="store_true", help="Also publish 720p/360p to /camera/image_raw")
    parser.add_argument("--raw-fps", type=float, default=10.0, help="FPS cap for /camera/image_raw")
    parser.add_argument("--stream-port", type=int, default=8080, help="MJPEG browser port (0 to disable)")
    args = parser.parse_args()

    detector = YOLO11TensorRT(args.engine, imgsz=640, conf_thresh=args.conf)
    markers = MarkerWorker(qr_hold_sec=args.qr_hold)
    streamer = MJPEGStreamer(args.stream_port) if args.stream_port > 0 else None

    ros_node = None
    det_pub = None
    img_pub = None
    raw_pub = None
    if HAS_ROS2 and not args.no_ros:
        rclpy.init()
        ros_node = Node("go2_yolo11_perception_v2")
        det_pub = ros_node.create_publisher(String, "/vision/detections", 10)
        if args.publish_image:
            img_pub = ros_node.create_publisher(CompressedImage, "/vision/annotated/compressed", 1)
        if args.publish_raw:
            raw_qos = QoSProfile(
                reliability=QoSReliabilityPolicy.BEST_EFFORT,
                history=QoSHistoryPolicy.KEEP_LAST,
                depth=1,
            )
            raw_pub = ros_node.create_publisher(Image, "/camera/image_raw", raw_qos)
        print("[ROS2] Publishing detections to /vision/detections")

    cap = open_go2_camera(iface=args.iface, use_hw_decode=args.hw_decode)
    if not cap.isOpened():
        raise RuntimeError(f"Could not open Go2 GStreamer camera on iface={args.iface}")

    frame_count = 0
    fps = 0.0
    t0 = time.perf_counter()
    last_raw_pub = 0.0
    raw_interval = 1.0 / max(args.raw_fps, 1.0)

    try:
        while True:
            ret, frame = cap.read()
            if not ret or frame is None:
                continue

            detections = detector.infer(frame)
            markers.submit(frame)
            qr_text, qr_pts, april_tags = markers.get_state()

            frame_count += 1
            dt = time.perf_counter() - t0
            if dt >= 1.0:
                fps = frame_count / dt
                summary = ", ".join(f"{d['class']}({d['conf']:.2f})" for d in detections) or "none"
                tag_str = f" | Tags: {[t[0] for t in april_tags]}" if april_tags else ""
                qr_str = f" | QR: {qr_text}" if qr_text else ""
                print(f"FPS: {fps:5.1f} | Detections: {summary}{qr_str}{tag_str}")
                frame_count = 0
                t0 = time.perf_counter()

            if det_pub is not None:
                msg = String()
                msg.data = json.dumps(
                    {
                        "fps": round(fps, 1),
                        "detections": detections,
                        "qr": qr_text,
                        "apriltags": [t[0] for t in april_tags],
                    }
                )
                det_pub.publish(msg)

            now_raw = time.perf_counter()
            send_raw = raw_pub is not None and (now_raw - last_raw_pub >= raw_interval)
            need_draw = args.show or img_pub is not None or (streamer is not None and streamer.has_clients) or send_raw
            if need_draw:
                annotated = draw_overlay(frame, detections, fps, qr_text, qr_pts, april_tags)
                if send_raw:
                    last_raw_pub = now_raw
                    small = cv2.resize(annotated, (640, 360), interpolation=cv2.INTER_AREA)
                    im = Image()
                    im.header.stamp = ros_node.get_clock().now().to_msg()
                    im.header.frame_id = "front_camera"
                    im.height, im.width = small.shape[:2]
                    im.encoding = "bgr8"
                    im.is_bigendian = 0
                    im.step = im.width * 3
                    im.data = small.tobytes()
                    raw_pub.publish(im)
                if img_pub is not None or (streamer is not None and streamer.has_clients):
                    ok, enc = cv2.imencode(".jpg", annotated, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
                    if ok:
                        jpeg_bytes = enc.tobytes()
                        if streamer is not None and streamer.has_clients:
                            streamer.update(jpeg_bytes, frame)
                        if img_pub is not None:
                            cmsg = CompressedImage()
                            cmsg.format = "jpeg"
                            cmsg.data = jpeg_bytes
                            img_pub.publish(cmsg)
                if args.show:
                    cv2.imshow("Go2 YOLO11n v2", annotated)
                    if (cv2.waitKey(1) & 0xFF) in (ord("q"), 27):
                        break
    except KeyboardInterrupt:
        pass
    finally:
        markers.close()
        cap.release()
        detector.close()
        if streamer is not None:
            streamer.close()
        if args.show:
            cv2.destroyAllWindows()
        if ros_node is not None:
            ros_node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
