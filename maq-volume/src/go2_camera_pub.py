#!/usr/bin/env python3
"""
Lightweight Unitree Go2 EDU Jetson Camera Publisher -> /camera/image_raw (ROS 2 Foxy).
Uses OpenCV GStreamer (no cv_bridge, no PyTorch, zero lag on laptop).

Run on the Go2 Jetson (unitree@192.168.123.18):
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    python3 ~/go2_camera_pub.py
"""

import argparse
import time

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import Image


def open_go2_camera(iface: str = "eth0") -> cv2.VideoCapture:
    pipeline = (
        f"udpsrc address=230.1.1.1 port=1720 multicast-iface={iface} ! "
        f"application/x-rtp, media=video, encoding-name=H264 ! "
        f"rtph264depay ! h264parse ! avdec_h264 ! videoconvert ! "
        f"video/x-raw, width=1280, height=720, format=BGR ! "
        f"appsink drop=1 max-buffers=1 sync=false"
    )
    return cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)


def main() -> None:
    parser = argparse.ArgumentParser(description="Go2 Jetson -> /camera/image_raw publisher")
    parser.add_argument("--iface", default="eth0", help="Multicast interface (default: eth0)")
    parser.add_argument("--fps", type=float, default=10.0, help="Publish rate limit in FPS (default: 10)")
    parser.add_argument("--width", type=int, default=640, help="Output width (default: 640)")
    parser.add_argument("--height", type=int, default=360, help="Output height (default: 360)")
    args = parser.parse_args()

    rclpy.init()
    node = Node("go2_camera_pub")
    qos = QoSProfile(
        reliability=QoSReliabilityPolicy.BEST_EFFORT,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=1,
    )
    pub = node.create_publisher(Image, "/camera/image_raw", qos)

    cap = open_go2_camera(args.iface)
    if not cap.isOpened():
        raise RuntimeError(f"Could not open Go2 GStreamer camera on iface={args.iface}")

    print(f"[CAM] Publishing {args.width}x{args.height} @ {args.fps:.0f} FPS -> /camera/image_raw")
    interval = 1.0 / max(args.fps, 1.0)
    last_pub = 0.0

    try:
        while rclpy.ok():
            ret, frame = cap.read()
            if not ret or frame is None:
                continue

            now = time.perf_counter()
            if now - last_pub < interval:
                continue
            last_pub = now

            small = cv2.resize(frame, (args.width, args.height), interpolation=cv2.INTER_AREA)
            msg = Image()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.header.frame_id = "front_camera"
            msg.height, msg.width = small.shape[:2]
            msg.encoding = "bgr8"
            msg.is_bigendian = 0
            msg.step = msg.width * 3
            msg.data = small.tobytes()
            pub.publish(msg)
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
