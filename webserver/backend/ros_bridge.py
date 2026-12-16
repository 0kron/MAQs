from __future__ import annotations

import struct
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


def _downsample_pointcloud2(msg: Any, max_points: int = 6000) -> List[float]:
    """Extract a flat [x, y, z, ...] list from a ROS 2 PointCloud2 message."""
    fields = {f.name: f for f in msg.fields}
    if not ("x" in fields and "y" in fields and "z" in fields):
        return []
    ox, oy, oz = fields["x"].offset, fields["y"].offset, fields["z"].offset
    step = msg.point_step
    total = msg.width * msg.height
    if total <= 0 or step <= 0:
        return []
    stride = max(1, total // max_points)
    endian = ">" if msg.is_bigendian else "<"
    data = bytes(msg.data)
    out: List[float] = []
    for i in range(0, total, stride):
        base = i * step
        if base + max(ox, oy, oz) + 4 > len(data):
            break
        x = struct.unpack_from(endian + "f", data, base + ox)[0]
        y = struct.unpack_from(endian + "f", data, base + oy)[0]
        z = struct.unpack_from(endian + "f", data, base + oz)[0]
        if -50.0 < x < 50.0 and -50.0 < y < 50.0 and -10.0 < z < 10.0:
            out.extend((round(x, 3), round(y, 3), round(z, 3)))
    return out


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
        self.latest_cloud_xyz: List[float] = []
        self.cloud_at: float = 0.0

        self.topic_stats: Dict[str, TopicStats] = {}
        self._init_topic_stats(config.active_profile())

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

    def switch_profile(self, profile_name: str) -> TopicProfile:
        self.config.profile = profile_name
        profile = self.config.active_profile()
        with self._lock:
            self._init_topic_stats(profile)
        return profile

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
        with self._lock:
            for key, val in toggles.items():
                if key in self.perception_toggles:
                    self.perception_toggles[key] = bool(val)
            return dict(self.perception_toggles)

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
                "cloud_xyz": self.latest_cloud_xyz if (cloud_age is not None and cloud_age <= 3.0) else [],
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
            # Go2 DDS publishers use RELIABLE QoS.
            reliable_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

            cmd_pub = node.create_publisher(Twist, profile.cmd_vel, 10)

            def on_odom(msg: Odometry) -> None:
                now = time.monotonic()
                p = msg.pose.pose.position
                q = msg.pose.pose.orientation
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
                    self.imu_yaw_rate = float(msg.angular_velocity.z)
                    self.imu_at = now
                    if profile.imu in self.topic_stats:
                        self.topic_stats[profile.imu].mark(now)

            def on_cloud(msg: PointCloud2) -> None:
                now = time.monotonic()
                if self.cloud_at > 0 and (now - self.cloud_at) < 0.2:
                    return
                pts = _downsample_pointcloud2(msg, max_points=4500)
                with self._lock:
                    self.latest_cloud_xyz = pts
                    self.cloud_at = now
                    if profile.cloud_base in self.topic_stats:
                        self.topic_stats[profile.cloud_base].mark(now)

            def on_battery(msg: BatteryState) -> None:
                now = time.monotonic()
                pct = float(msg.percentage)
                if 0.0 <= pct <= 1.0:
                    pct *= 100.0
                with self._lock:
                    self.battery_pct = round(pct, 1)
                    self.battery_voltage = round(float(msg.voltage), 2)
                    self.battery_at = now

            def make_image_cb(cam_id: str, topic_name: str):
                def on_image(msg: Image) -> None:
                    if cv2 is None or np is None:
                        return
                    now = time.monotonic()
                    cam = self.cameras[cam_id]
                    if cam.last_frame_at > 0 and (now - cam.last_frame_at) < (1.0 / max(1, cam.target_fps)):
                        return
                    arr = np.frombuffer(msg.data, dtype=np.uint8)
                    channels = 3 if msg.encoding in ("rgb8", "bgr8") else 1
                    try:
                        frame = arr.reshape((msg.height, msg.width, channels))
                        if msg.encoding == "rgb8":
                            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
                    except ValueError:
                        return
                    jpeg = self._encode_frame(cam, frame)
                    if jpeg:
                        with self._lock:
                            cam.latest_jpeg = jpeg
                            cam.last_frame_at = now
                            cam.frame_times.append(now)
                            if topic_name in self.topic_stats:
                                self.topic_stats[topic_name].mark(now)

                return on_image

            node.create_subscription(Odometry, profile.odom, on_odom, reliable_qos)
            node.create_subscription(Imu, profile.imu, on_imu, reliable_qos)
            node.create_subscription(PointCloud2, profile.cloud_base, on_cloud, reliable_qos)
            node.create_subscription(
                Image, profile.camera_primary, make_image_cb("primary", profile.camera_primary), reliable_qos
            )
            node.create_subscription(
                Image, profile.camera_secondary, make_image_cb("secondary", profile.camera_secondary), reliable_qos
            )

            if profile.battery == "/battery_state":
                node.create_subscription(BatteryState, profile.battery, on_battery, reliable_qos)

            if UNITREE_GO_AVAILABLE:
                def on_front_video(msg: Go2FrontVideoData) -> None:
                    now = time.monotonic()
                    cam = self.cameras["primary"]
                    raw = bytes(msg.video720p) if cam.resolution in ("native", "1080p", "720p") else bytes(msg.video360p)
                    if not raw:
                        raw = bytes(msg.video720p) or bytes(msg.video360p)
                    if not raw:
                        return
                    with self._lock:
                        cam.latest_jpeg = raw
                        cam.width = 1280 if cam.resolution in ("native", "1080p", "720p") else 640
                        cam.height = 720 if cam.resolution in ("native", "1080p", "720p") else 360
                        cam.last_frame_at = now
                        cam.frame_times.append(now)
                        if "/frontvideostream" in self.topic_stats:
                            self.topic_stats["/frontvideostream"].mark(now)

                def on_lowstate(msg: LowState) -> None:
                    now = time.monotonic()
                    with self._lock:
                        self.joints = [float(m.q) for m in msg.motor_state[:12]]
                        self.joints_at = now
                        if hasattr(msg, "bms_state"):
                            self.battery_pct = float(msg.bms_state.soc)
                            self.battery_at = now
                        if profile.lowstate in self.topic_stats:
                            self.topic_stats[profile.lowstate].mark(now)

                node.create_subscription(Go2FrontVideoData, "/frontvideostream", on_front_video, reliable_qos)
                node.create_subscription(LowState, profile.lowstate, on_lowstate, reliable_qos)

            def publish_cmd() -> None:
                self.authority.check_watchdog()
                if self.config.profile == "bag":
                    return
                twist = Twist()
                twist.linear.x = self.authority.current_twist.vx
                twist.linear.y = self.authority.current_twist.vy
                twist.angular.z = self.authority.current_twist.wz
                cmd_pub.publish(twist)

            node.create_timer(0.05, publish_cmd)  # 20 Hz command loop
            self.ros2_connected = True
            self.ros2_error = None

            while not self._stop_event.is_set() and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.05)

            node.destroy_node()
            rclpy.shutdown()
        except Exception as exc:
            self.ros2_connected = False
            self.ros2_error = str(exc)
