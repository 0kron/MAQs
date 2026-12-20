#!/usr/bin/env bash
set -euo pipefail

NAME="${1:-go2_$(date +%Y%m%d_%H%M%S)}"
OUT_DIR="${BAG_DIR:-$HOME/bags}/$NAME"
mkdir -p "$(dirname "$OUT_DIR")"

echo "Recording Go2 bag to: $OUT_DIR"
echo "Press Ctrl+C to stop recording cleanly."

ros2 bag record -o "$OUT_DIR" \
  /utlidar/robot_odom \
  /utlidar/robot_pose \
  /tf \
  /tf_static \
  /lowstate \
  /lf/lowstate \
  /sportmodestate \
  /lf/sportmodestate \
  /utlidar/imu \
  /utlidar/cloud_base \
  /utlidar/cloud \
  /utlidar/cloud_deskewed \
  /utlidar/voxel_map \
  /uslam/cloud_map \
  /frontvideostream \
  /camera/image_raw \
  /camera/arm/image_raw \
  /audio_msg \
  /arm/action/state \
  /arm_Feedback
