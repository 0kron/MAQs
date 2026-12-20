#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
profile=${1:-demo}
case "$profile" in
  demo|sim|bag|real|webrtc) ;;
  *) echo "Usage: bash start.sh [demo|sim|bag|real|webrtc]" >&2; exit 2 ;;
esac
if [[ "$profile" == demo || ! -f frontend/dist/index.html || "${REBUILD:-0}" == 1 ]]; then
  if [[ -s "$HOME/.nvm/nvm.sh" ]]; then source "$HOME/.nvm/nvm.sh"; fi
  cd frontend
  if [[ ! -x node_modules/.bin/vite || package-lock.json -nt node_modules/.package-lock.json ]]; then
    npm ci --no-audit --no-fund
  fi
  if [[ "$profile" == demo ]]; then exec npm run demo; fi
  npm run build
  cd ..
fi
if [[ -f /opt/ros/humble/setup.bash ]]; then source /opt/ros/humble/setup.bash; fi
for setup in "$HOME/ros2_ws/install/setup.bash" "$PWD/../maq-volume/install/setup.bash"; do
  if [[ -f "$setup" ]]; then source "$setup"; fi
done
if [[ "$profile" == real && -f "$PWD/../maq-volume/.sdk_go2" ]]; then source "$PWD/../maq-volume/.sdk_go2"; fi
if [[ "$profile" == webrtc && -f .ros/install/setup.bash ]]; then source .ros/install/setup.bash; fi
if [[ "$profile" == sim && -f ../go2_sim_ws/install/setup.bash ]]; then source ../go2_sim_ws/install/setup.bash; fi
if [[ "$profile" == webrtc ]]; then export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"; fi
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
export MAQS_ROS_PROFILE="$profile"

# Auto-launch maq_vision alongside the web interface (disable with START_VISION=0)
VISION_PID=""
if [[ "${START_VISION:-1}" == 1 ]] && command -v ros2 >/dev/null 2>&1; then
  VISION_TOPIC="/camera/image_raw"
  if [[ "$profile" == sim ]]; then VISION_TOPIC="/rgb_image"; fi
  echo "Starting maq_vision (image_topic=$VISION_TOPIC)..."
  ros2 launch maq_vision vision.launch.py image_topic:="$VISION_TOPIC" &
  VISION_PID=$!
fi
trap 'if [[ -n "$VISION_PID" ]]; then kill "$VISION_PID" 2>/dev/null || true; fi' EXIT INT TERM

if [[ -f .venv/bin/activate ]]; then source .venv/bin/activate; fi
cd backend
python3 -m uvicorn app:app --host 127.0.0.1 --port 8000 --ws-per-message-deflate false
