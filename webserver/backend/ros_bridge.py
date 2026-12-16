from __future__ import annotations

import json
import subprocess

import struct
import math
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Any, Deque, Dict, List, Optional, Tuple

from authority import ControlAuthority
from config import BackendConfig, TopicProfile

try:
    import cv2  # type: ignore
    import numpy as np  # type: ignore
except ImportError:  # pragma: no cover
    cv2 = None
    np = None

try:
    import rclpy  # type: ignore
    from geometry_msgs.msg import Twist  # type: ignore
    from nav_msgs.msg import Odometry  # type: ignore
    from rclpy.node import Node  # type: ignore
    from rclpy.qos import QoSProfile, ReliabilityPolicy  # type: ignore
    from sensor_msgs.msg import BatteryState, Image, Imu, PointCloud2  # type: ignore

    RCLPY_AVAILABLE = True
except ImportError:  # pragma: no cover
    RCLPY_AVAILABLE = False

try:
    from unitree_go.msg import Go2FrontVideoData, LowState  # type: ignore

    UNITREE_GO_AVAILABLE = True
except ImportError:  # pragma: no cover
    UNITREE_GO_AVAILABLE = False


RESOLUTION_PRESETS: Dict[str, Optional[Tuple[int, int]]] = {
    "native": None,
    "1080p": (1920, 1080),
    "720p": (1280, 720),
    "480p": (854, 480),
}


@dataclass
class CameraState:
    cam_id: str
    resolution: str = "native"
    target_fps: int = 30
    jpeg_quality: int = 92
    latest_jpeg: Optional[bytes] = None
    width: int = 0
    height: int = 0
    last_frame_at: float = 0.0
    frame_times: Deque[float] = field(default_factory=lambda: deque(maxlen=40))

    @property
    def fps(self) -> float:
        if len(self.frame_times) < 2:
            return 0.0
        span = self.frame_times[-1] - self.frame_times[0]
        return round((len(self.frame_times) - 1) / span, 1) if span > 0 else 0.0


@dataclass
class TopicStats:
    topic: str
    msg_type: str
    last_received_at: float = 0.0
    timestamps: Deque[float] = field(default_factory=lambda: deque(maxlen=30))

    def mark(self, now: float) -> None:
        self.last_received_at = now
        self.timestamps.append(now)

    def rate_hz(self) -> float:
        if len(self.timestamps) < 2:
            return 0.0
        span = self.timestamps[-1] - self.timestamps[0]
        return round((len(self.timestamps) - 1) / span, 1) if span > 0 else 0.0


def _cloud_packet(msg, pose):
    """Little endian float32 pose (xyz, xyzw), then body-frame xyz triples."""
    fields = {f.name: f for f in msg.fields}
    if not msg.height or not msg.width or not all(
        k in fields and fields[k].datatype == 7 and 0 <= fields[k].offset <= msg.point_step - 4
        for k in "xyz"
    ):
        return None
    if msg.row_step < msg.width * msg.point_step or len(msg.data) < msg.height * msg.row_step:
        return None
    points = np.stack([
        np.ndarray((msg.height, msg.width), dtype=">f4" if msg.is_bigendian else "<f4",
                   buffer=msg.data, offset=fields[k].offset, strides=(msg.row_step, msg.point_step))
        for k in "xyz"
    ], axis=-1).reshape(-1, 3)
    if len(points) > 40000:
        points = points[np.linspace(0, len(points)-1, 40000, dtype=int)]
    points = points[np.all(np.abs(points) < [50,50,10], axis=1)]
    header = [pose[k] for k in ("x","y","z","qx","qy","qz","qw")] if pose else [math.nan]*7
    return struct.pack("<7f", *header) + points.astype("<f4", copy=False).tobytes()


def _raw_frame(msg):
    channels = {"rgb8":3,"bgr8":3,"mono8":1,"rgba8":4,"bgra8":4}.get(msg.encoding)
    if not channels or msg.step < msg.width*channels or len(msg.data) < msg.height*msg.step:
        return None
    pixels = np.ndarray((msg.height,msg.width,channels), dtype=np.uint8, buffer=msg.data,
                        strides=(msg.step,channels,1))
    conversion = {"rgb8":cv2.COLOR_RGB2BGR,"rgba8":cv2.COLOR_RGBA2BGR,"bgra8":cv2.COLOR_BGRA2BGR}
    return cv2.cvtColor(pixels,conversion[msg.encoding]) if msg.encoding in conversion else pixels


def _front_frame(msg, decoder=None):
    for attr in ("video720p","data","video360p"):
        raw = bytes(getattr(msg,attr,b""))
        if not raw:
            continue
        if raw.startswith((b"\xff\xd8", b"\x89PNG")):
            frame = cv2.imdecode(np.frombuffer(raw,np.uint8),cv2.IMREAD_COLOR)
            if frame is not None:
                return frame
        elif decoder is not None and raw.startswith((b"\0\0\1", b"\0\0\0\1")):
            try:
                frames = [f for packet in decoder.parse(raw) for f in decoder.decode(packet)]
                if frames:
                    return frames[-1].to_ndarray(format="bgr24")
                return None
            except ValueError:
                return None
    return None


class RosBridgeManager:
    """Native ROS 2 (rclpy) bridge for telemetry, high-quality Go2 camera streaming,
    live perception toggles, LiDAR point clouds, and /cmd_vel publishing."""

    def __init__(self, config: BackendConfig, authority: ControlAuthority) -> None:
        self.config = config
        self.authority = authority
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None

        self.ros2_connected: bool = False
        self.ros2_error: Optional[str] = None

        self.cameras: Dict[str, CameraState] = {
            "primary": CameraState(
                cam_id="primary",
                resolution=config.default_resolution,
                target_fps=config.default_target_fps,
                jpeg_quality=config.default_jpeg_quality,
            ),
            "secondary": CameraState(
                cam_id="secondary",
                resolution=config.default_resolution,
                target_fps=config.default_target_fps,
                jpeg_quality=config.default_jpeg_quality,
            ),
        }

        self.perception_toggles: Dict[str, bool] = {
            "yolo": False,
            "qr": False,
            "apriltag": False,
            "gauge": False,
            "hazmat": False,
            "acuity": False,
        }
        self.latest_detections: List[Dict[str, Any]] = []
        self.inference_fps: float = 0.0
        self.inference_ms: float = 0.0
        self._annotated_last_at: float = 0.0

        self.pose: Optional[Dict[str, Any]] = None
        self.pose_at: float = 0.0
        self.joints: Optional[List[float]] = None
        self.joints_at: float = 0.0
        self.battery_pct: Optional[float] = None
        self.battery_voltage: Optional[float] = None
        self.battery_at: float = 0.0
        self.imu_yaw_rate: Optional[float] = None
        self.imu_at: float = 0.0
        self.localization_ok: bool = False
        self.cloud_packet = None
        self.cmd_subscribers = 0
        self.cloud_at: float = 0.0

        self.topic_stats: Dict[str, TopicStats] = {}
        self._init_topic_stats(config.active_profile())
        if config.profile == "webrtc":
            for topic in ("/utlidar/imu","/frontvideostream","/lowstate"):
                self.topic_stats.pop(topic, None)

    def _init_topic_stats(self, profile: TopicProfile) -> None:
        self.topic_stats = {
            profile.odom: TopicStats(profile.odom, "nav_msgs/msg/Odometry"),
            profile.imu: TopicStats(profile.imu, "sensor_msgs/msg/Imu"),
            profile.cloud_base: TopicStats(profile.cloud_base, "sensor_msgs/msg/PointCloud2"),
            "/frontvideostream": TopicStats("/frontvideostream", "unitree_go/msg/Go2FrontVideoData"),
            profile.camera_primary: TopicStats(profile.camera_primary, "sensor_msgs/msg/Image"),
            profile.camera_secondary: TopicStats(profile.camera_secondary, "sensor_msgs/msg/Image"),
            profile.lowstate: TopicStats(profile.lowstate, "unitree_go/msg/LowState"),
            profile.cmd_vel: TopicStats(profile.cmd_vel, "geometry_msgs/msg/Twist"),
        }

    def start(self) -> None:
        if not RCLPY_AVAILABLE:
            self.ros2_connected = False
            self.ros2_error = "rclpy not available in this Python environment (source ROS 2 to connect)"
            return
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._spin_ros, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)

    def set_camera_settings(
        self,
        cam_id: str,
        resolution: Optional[str] = None,
        target_fps: Optional[int] = None,
        jpeg_quality: Optional[int] = None,
    ) -> Dict[str, Any]:
        cam = self.cameras.get(cam_id)
        if not cam:
            raise KeyError(f"Unknown camera: {cam_id}")
        with self._lock:
            if resolution in RESOLUTION_PRESETS:
                cam.resolution = resolution
            if target_fps is not None:
                cam.target_fps = max(1, min(60, int(target_fps)))
            if jpeg_quality is not None:
                cam.jpeg_quality = max(50, min(98, int(jpeg_quality)))
            return {
                "cam_id": cam.cam_id,
                "resolution": cam.resolution,
                "target_fps": cam.target_fps,
                "jpeg_quality": cam.jpeg_quality,
            }

    def set_perception_toggles(self, toggles: Dict[str, bool]) -> Dict[str, bool]:
        param_map = {
            "yolo": "enable_yolo",
            "qr": "enable_qr",
            "apriltag": "enable_apriltag",
            "gauge": "enable_gauge_vit",
            "hazmat": "enable_hazmat_vit",
            "acuity": "enable_acuity_vit",
        }
        changed = []
        with self._lock:
            for key, val in toggles.items():
                if key in self.perception_toggles:
                    self.perception_toggles[key] = bool(val)
                    if key in param_map:
                        changed.append((param_map[key], "true" if val else "false"))
            out = dict(self.perception_toggles)
        for pname, pval in changed:
            try:
                subprocess.Popen(
                    ["ros2", "param", "set", "/maq_vision_node", pname, pval],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
            except Exception:
                pass
        return out

    def _encode_frame(self, cam: CameraState, bgr_frame: Any) -> Optional[bytes]:
        if cv2 is None or bgr_frame is None:
            return None
        target = RESOLUTION_PRESETS.get(cam.resolution)
        frame = bgr_frame
        if target is not None:
            h, w = frame.shape[:2]
            tw, th = target
            if w > tw or h > th:
                scale = min(tw / w, th / h)
                frame = cv2.resize(
                    frame,
                    (max(1, int(w * scale)), max(1, int(h * scale))),
                    interpolation=cv2.INTER_AREA,
                )
        cam.height, cam.width = frame.shape[:2]
        ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), cam.jpeg_quality])
        return buf.tobytes() if ok else None

    def get_camera_frame(self, cam_id: str) -> Tuple[Optional[bytes], Dict[str, Any]]:
        cam = self.cameras.get(cam_id)
        if not cam:
            return None, {}
        now = time.monotonic()
        with self._lock:
            age_s = (now - cam.last_frame_at) if cam.last_frame_at > 0 else None
            status = "disconnected"
            if age_s is not None:
                status = "frozen" if age_s > self.config.video_frozen_s else "live"
            meta = {
                "cam_id": cam.cam_id,
                "status": status,
                "age_s": round(age_s, 2) if age_s is not None else None,
                "fps": cam.fps,
                "width": cam.width,
                "height": cam.height,
                "resolution": cam.resolution,
                "target_fps": cam.target_fps,
                "jpeg_quality": cam.jpeg_quality,
            }
            return cam.latest_jpeg, meta

    def telemetry_snapshot(self) -> Dict[str, Any]:
        now = time.monotonic()
        stale_s = self.config.telemetry_stale_s
        with self._lock:
            pose_age = (now - self.pose_at) if self.pose_at > 0 else None
            battery_age = (now - self.battery_at) if self.battery_at > 0 else None
            imu_age = (now - self.imu_at) if self.imu_at > 0 else None
            cloud_age = (now - self.cloud_at) if self.cloud_at > 0 else None

            cam_meta = {}
            for cid, cam in self.cameras.items():
                age = (now - cam.last_frame_at) if cam.last_frame_at > 0 else None
                status = "disconnected" if age is None else ("frozen" if age > self.config.video_frozen_s else "live")
                cam_meta[cid] = {
                    "status": status,
                    "age_s": round(age, 2) if age is not None else None,
                    "fps": cam.fps,
                    "width": cam.width,
                    "height": cam.height,
                    "resolution": cam.resolution,
                    "target_fps": cam.target_fps,
                    "jpeg_quality": cam.jpeg_quality,
                }

            topics = []
            for stat in self.topic_stats.values():
                t_age = (now - stat.last_received_at) if stat.last_received_at > 0 else None
                topics.append(
                    {
                        "topic": stat.topic,
                        "msg_type": stat.msg_type,
                        "hz": stat.rate_hz(),
                        "age_s": round(t_age, 2) if t_age is not None else None,
                        "stale": t_age is None or t_age > stale_s,
                    }
                )

            return {
                "profile": self.config.profile,
                "ros2_connected": self.ros2_connected,
                "ros2_error": self.ros2_error,
                "pose": self.pose,
                "pose_age_s": round(pose_age, 2) if pose_age is not None else None,
                "pose_stale": pose_age is None or pose_age > stale_s,
                "localization_ok": self.localization_ok and (pose_age is not None and pose_age <= stale_s),
                "joints": self.joints,
                "cloud_fresh": cloud_age is not None and cloud_age <= 1.0,
                "cmd_subscribers": self.cmd_subscribers,
                "battery": {
                    "percentage": self.battery_pct,
                    "voltage": self.battery_voltage,
                    "age_s": round(battery_age, 2) if battery_age is not None else None,
                    "stale": battery_age is None or battery_age > stale_s,
                    "warning": self.battery_pct is not None and self.battery_pct < 20.0,
                },
                "imu": {
                    "yaw_rate": self.imu_yaw_rate,
                    "age_s": round(imu_age, 2) if imu_age is not None else None,
                    "stale": imu_age is None or imu_age > stale_s,
                },
                "cameras": cam_meta,
                "perception": {
                    "toggles": dict(self.perception_toggles),
                    "inference_fps": self.inference_fps,
                    "inference_ms": self.inference_ms,
                    "detections": list(self.latest_detections),
                },
                "topics": topics,
                "thresholds": {
                    "telemetry_stale_s": self.config.telemetry_stale_s,
                    "video_frozen_s": self.config.video_frozen_s,
                    "teleop_watchdog_ms": self.config.teleop_watchdog_ms,
                },
            }

    def _spin_ros(self) -> None:  # pragma: no cover
        try:
            rclpy.init()
            profile = self.config.active_profile()
            node = Node("maqs_competition_backend")
            reliability = (ReliabilityPolicy.BEST_EFFORT if profile.name in ("webrtc","sim")
                           else ReliabilityPolicy.RELIABLE)
            sensor_qos = QoSProfile(depth=2, reliability=reliability)

            cmd_pub = None if profile.name == "bag" else node.create_publisher(Twist, profile.cmd_vel, 1)

            def on_odom(msg: Odometry) -> None:
                now = time.monotonic()
                p = msg.pose.pose.position
                q = msg.pose.pose.orientation
                if not all(map(math.isfinite, (p.x,p.y,p.z,q.x,q.y,q.z,q.w))):
                    return
                with self._lock:
                    self.pose = {
                        "x": float(p.x),
                        "y": float(p.y),
                        "z": float(p.z),
                        "qx": float(q.x),
                        "qy": float(q.y),
                        "qz": float(q.z),
                        "qw": float(q.w),
                    }
                    self.pose_at = now
                    self.localization_ok = True
                    if profile.odom in self.topic_stats:
                        self.topic_stats[profile.odom].mark(now)

            def on_imu(msg: Imu) -> None:
                now = time.monotonic()
                with self._lock:
                    self.imu_yaw_rate = float(msg.angular_velocity.z) if math.isfinite(msg.angular_velocity.z) else None
                    self.imu_at = now
                    if profile.imu in self.topic_stats:
                        self.topic_stats[profile.imu].mark(now)

            def on_cloud(msg: PointCloud2) -> None:
                now = time.monotonic()
                if self.cloud_at > 0 and (now - self.cloud_at) < 0.1:
                    return
                pose = self.pose if now-self.pose_at < .25 else None
                frame = msg.header.frame_id.strip("/")
                if frame == "odom":
                    pose = dict(x=0,y=0,z=0,qx=0,qy=0,qz=0,qw=1)
                elif frame not in ("base_link", "base", "base_footprint"):
                    pose = None
                packet = _cloud_packet(msg, pose)
                if not packet:
                    return
                with self._lock:
                    self.cloud_packet = packet
                    self.cloud_at = now
                    if profile.cloud_base in self.topic_stats:
                        self.topic_stats[profile.cloud_base].mark(now)

            def on_battery(msg: BatteryState) -> None:
                now = time.monotonic()
                pct = float(msg.percentage)
                if 0.0 <= pct <= 1.0:
                    pct *= 100.0
                with self._lock:
                    self.battery_pct = round(pct, 1) if math.isfinite(pct) else None
                    self.battery_voltage = round(float(msg.voltage), 2) if math.isfinite(msg.voltage) else None
                    self.battery_at = now

            def make_image_cb(cam_id: str, topic_name: str):
                def on_image(msg: Image) -> None:
                    if cv2 is None or np is None:
                        return
                    now = time.monotonic()
                    cam = self.cameras[cam_id]
                    if cam.last_frame_at > 0 and (now - cam.last_frame_at) < (0.95 / max(1, cam.target_fps)):
                        return
                    frame = _raw_frame(msg)
                    jpeg = self._encode_frame(cam, frame)
                    if jpeg:
                        with self._lock:
                            if cam_id == "primary" and topic_name != "/maq_vision/annotated_image":
                                if any(self.perception_toggles.values()) and (now - self._annotated_last_at) < 1.5:
                                    if topic_name in self.topic_stats:
                                        self.topic_stats[topic_name].mark(now)
                                    return
                            if topic_name == "/maq_vision/annotated_image":
                                self._annotated_last_at = now
                            cam.latest_jpeg = jpeg
                            cam.last_frame_at = now
                            cam.frame_times.append(now)
                            if topic_name in self.topic_stats:
                                self.topic_stats[topic_name].mark(now)

                return on_image

            node.create_subscription(Odometry, profile.odom, on_odom, sensor_qos)
            if profile.name != "webrtc":
                node.create_subscription(Imu, profile.imu, on_imu, sensor_qos)
            node.create_subscription(PointCloud2, profile.cloud_base, on_cloud, sensor_qos)
            node.create_subscription(
                Image, profile.camera_primary, make_image_cb("primary", profile.camera_primary), sensor_qos
            )
            node.create_subscription(
                Image, profile.camera_secondary, make_image_cb("secondary", profile.camera_secondary), sensor_qos
            )
            node.create_subscription(
                Image, "/maq_vision/annotated_image", make_image_cb("primary", "/maq_vision/annotated_image"), sensor_qos
            )
            try:
                from std_msgs.msg import String as RosString
                def on_vision_detections(msg: RosString) -> None:
                    try:
                        data = json.loads(msg.data)
                        if isinstance(data, list):
                            with self._lock:
                                self.latest_detections = data
                    except Exception:
                        pass
                node.create_subscription(RosString, "/maq_vision/detections", on_vision_detections, sensor_qos)
            except Exception:
                pass

            if profile.battery == "/battery_state":
                node.create_subscription(BatteryState, profile.battery, on_battery, sensor_qos)

            if UNITREE_GO_AVAILABLE and profile.name in ("real", "bag"):
                import av
                decoder = av.CodecContext.create("h264", "r")
                def on_front_video(msg: Go2FrontVideoData) -> None:
                    now = time.monotonic()
                    cam = self.cameras["primary"]
                    self.topic_stats["/frontvideostream"].mark(now)
                    if now - self.topic_stats[profile.camera_primary].last_received_at < 1:
                        return
                    frame = _front_frame(msg, decoder)
                    if frame is None or now - cam.last_frame_at < .95 / cam.target_fps:
                        return
                    jpeg = self._encode_frame(cam,frame)
                    if jpeg:
                        with self._lock:
                            cam.latest_jpeg = jpeg
                            cam.last_frame_at = now
                            cam.frame_times.append(now)

                def on_lowstate(msg: LowState) -> None:
                    now = time.monotonic()
                    with self._lock:
                        self.joints = [float(m.q) for m in msg.motor_state[:12]]
                        if not all(map(math.isfinite,self.joints)):
                            self.joints = None
                        self.joints_at = now
                        if hasattr(msg, "bms_state"):
                            self.battery_pct = float(msg.bms_state.soc)
                            self.battery_at = now
                        if profile.lowstate in self.topic_stats:
                            self.topic_stats[profile.lowstate].mark(now)

                node.create_subscription(Go2FrontVideoData, "/frontvideostream", on_front_video, sensor_qos)
                node.create_subscription(LowState, profile.lowstate, on_lowstate, sensor_qos)

            def publish_cmd() -> None:
                self.authority.check_watchdog()
                if cmd_pub is None:
                    return
                self.cmd_subscribers = cmd_pub.get_subscription_count()
                twist = Twist()
                twist.linear.x = self.authority.current_twist.vx
                twist.linear.y = self.authority.current_twist.vy
                twist.angular.z = self.authority.current_twist.wz
                cmd_pub.publish(twist)
                self.topic_stats[profile.cmd_vel].mark(time.monotonic())

            node.create_timer(0.05, publish_cmd)  # 20 Hz command loop
            self.ros2_connected = True
            self.ros2_error = None

            while not self._stop_event.is_set() and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.05)

            if cmd_pub is not None:
                cmd_pub.publish(Twist())
            node.destroy_node()
            rclpy.shutdown()
        except Exception as exc:
            self.ros2_connected = False
            self.ros2_error = str(exc)
