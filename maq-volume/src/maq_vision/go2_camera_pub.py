#!/usr/bin/env python3
"""
High-FPS HD Unitree Go2 Jetson Camera Publisher -> /camera/image_raw/compressed (ROS 2 Foxy).
Publishes 1280x720 JPEG frames. Throughput depends on the network and scene.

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
from sensor_msgs.msg import CompressedImage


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
    parser = argparse.ArgumentParser(description="Go2 Jetson -> /camera/image_raw/compressed (HD JPEG)")
    parser.add_argument("--iface", default="eth0", help="Multicast interface (default: eth0)")
    parser.add_argument("--fps", type=float, default=15.0, help="Publish FPS cap (default: 15)")
    parser.add_argument("--width", type=int, default=1280, help="Output width (default: 1280)")
    parser.add_argument("--height", type=int, default=720, help="Output height (default: 720)")
    parser.add_argument("--quality", type=int, default=92, help="JPEG quality 50-95 (default: 92)")
    args = parser.parse_args()

    if not (50 <= args.quality <= 95 and args.fps > 0 and args.width > 0 and args.height > 0):
        parser.error("Use quality 50-95 and positive dimensions and FPS")
    rclpy.init()
    node = Node("go2_camera_pub")
    qos = QoSProfile(
        reliability=QoSReliabilityPolicy.BEST_EFFORT,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=1,
    )
    pub = node.create_publisher(CompressedImage, "/camera/image_raw/compressed", qos)

    cap = open_go2_camera(args.iface)
    if not cap.isOpened():
        raise RuntimeError(f"Could not open Go2 GStreamer camera on iface={args.iface}")

    print(f"[CAM] Publishing {args.width}x{args.height} JPEG (q={args.quality}) @ {args.fps} FPS on /camera/image_raw/compressed")
    min_dt = 1.0 / max(1.0, args.fps)
    last_t = 0.0
    enc_params = [int(cv2.IMWRITE_JPEG_QUALITY), args.quality]

    try:
        while rclpy.ok():
            ok, frame = cap.read()
            if not ok or frame is None:
                continue
            now = time.monotonic()
            if now - last_t < min_dt:
                continue
            last_t = now

            if frame.shape[1] != args.width or frame.shape[0] != args.height:
                frame = cv2.resize(frame, (args.width, args.height), interpolation=cv2.INTER_AREA)

            ok_jpg, buf = cv2.imencode(".jpg", frame, enc_params)
            if not ok_jpg:
                continue

            msg = CompressedImage()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.header.frame_id = "front_camera"
            msg.format = "jpeg"
            msg.data = buf.tobytes()
            pub.publish(msg)
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
