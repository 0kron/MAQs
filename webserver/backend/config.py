from __future__ import annotations

from dataclasses import replace, dataclass, field
from typing import Dict


@dataclass
class TopicProfile:
    name: str
    description: str
    odom: str
    pose: str
    lowstate: str
    lowstate_fallback: str
    imu: str
    cloud_base: str
    cloud_raw: str
    cloud_map: str
    voxel_map: str
    cmd_vel: str
    camera_primary: str
    camera_secondary: str
    battery: str
    tf: str = "/tf"
    tf_static: str = "/tf_static"


PROFILES: Dict[str, TopicProfile] = {
    "real": TopicProfile(
        name="real",
        description="Physical Unitree Go2 via native ROS 2 DDS",
        odom="/utlidar/robot_odom",
        pose="/utlidar/robot_pose",
        lowstate="/lowstate",
        lowstate_fallback="/lf/lowstate",
        imu="/utlidar/imu",
        cloud_base="/utlidar/cloud_base",
        cloud_raw="/utlidar/cloud",
        cloud_map="/uslam/cloud_map",
        voxel_map="/utlidar/voxel_map",
        cmd_vel="/cmd_vel",
        camera_primary="/camera/image_raw",
        camera_secondary="/camera/arm/image_raw",
        battery="/lowstate",
    ),
    "sim": TopicProfile(
        name="sim",
        description="Simulated Go2 (go2_sim_ws / Gazebo)",
        odom="/odom",
        pose="/robot_pose",
        lowstate="/lowstate",
        lowstate_fallback="/lf/lowstate",
        imu="/imu/data",
        cloud_base="/utlidar/cloud_base",
        cloud_raw="/velodyne_points",
        cloud_map="/map_cloud",
        voxel_map="/voxel_map",
        cmd_vel="/cmd_vel",
        camera_primary="/camera/image_raw",
        camera_secondary="/arm_camera/image_raw",
        battery="/battery_state",
    ),
    "bag": TopicProfile(
        name="bag",
        description="ROS 2 bag playback (read-only telemetry & perception)",
        odom="/utlidar/robot_odom",
        pose="/utlidar/robot_pose",
        lowstate="/lowstate",
        lowstate_fallback="/lf/lowstate",
        imu="/utlidar/imu",
        cloud_base="/utlidar/cloud_base",
        cloud_raw="/utlidar/cloud",
        cloud_map="/uslam/cloud_map",
        voxel_map="/utlidar/voxel_map",
        cmd_vel="/cmd_vel",
        camera_primary="/camera/image_raw",
        camera_secondary="/camera/arm/image_raw",
        battery="/lowstate",
    ),
}


PROFILES["webrtc"] = replace(
    PROFILES["real"], name="webrtc", description="Single Go2 via go2_robot_sdk",
    odom="/odom", cloud_base="/point_cloud2",
)


@dataclass
class BackendConfig:
    profile: str = "real"
    teleop_watchdog_ms: int = 500
    telemetry_stale_s: float = 1.5
    video_frozen_s: float = 2.0
    default_jpeg_quality: int = 95
    default_resolution: str = "native"
    default_target_fps: int = 30
    sessions_dir: str = "sessions"
    capabilities: Dict[str, bool] = field(
        default_factory=lambda: {
            "teleop": True,
            "camera": True,
            "map_3d": True,
            "perception_live": True,
            "findings": True,
            "nav_goals": False,
            "task_execution": False,
            "map_management": False,
            "audio": False,
            "arm_teleop": False,
        }
    )

    def active_profile(self) -> TopicProfile:
        return PROFILES.get(self.profile, PROFILES["real"])
