#!/usr/bin/env bash
# Single WebRTC Go2. Keep the same twist_mux routing as robot.launch.py.
set -eo pipefail
cd "$(dirname "$0")"
: "${ROBOT_IP:?Set ROBOT_IP to one reachable Go2 WebRTC address}"
[[ "$ROBOT_IP" != *,* ]] || { echo "Only one robot is supported" >&2; exit 2; }
source /opt/ros/humble/setup.bash
if [[ -f .ros/install/setup.bash ]]; then
  source .ros/install/setup.bash
else
  source ../maq-volume/install/setup.bash
fi
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export CONN_TYPE=webrtc
if [[ -f .venv/bin/activate ]]; then source .venv/bin/activate; fi
python3 -c 'import go2_robot_sdk.main'
"$(ros2 pkg prefix twist_mux)/lib/twist_mux/twist_mux" --ros-args --params-file "$PWD/../maq-volume/src/go2_robot_sdk/config/twist_mux.yaml" &
mux=$!
trap 'kill "$mux" 2>/dev/null || true' EXIT
python3 -m go2_robot_sdk.main
