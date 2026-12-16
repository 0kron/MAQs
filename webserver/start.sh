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
if [[ "$profile" == webrtc && -f .ros/install/setup.bash ]]; then source .ros/install/setup.bash; fi
if [[ "$profile" == sim && -f ../go2_sim_ws/install/setup.bash ]]; then source ../go2_sim_ws/install/setup.bash; fi
if [[ "$profile" == webrtc ]]; then export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"; fi
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
export MAQS_ROS_PROFILE="$profile"
if [[ -f .venv/bin/activate ]]; then source .venv/bin/activate; fi
cd backend
exec python3 -m uvicorn app:app --host 127.0.0.1 --port 8000 --ws-per-message-deflate false
