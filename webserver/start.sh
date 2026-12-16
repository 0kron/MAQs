#!/usr/bin/env bash
set -euo pipefail

PROFILE="${1:-real}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

export NVM_DIR="$HOME/.nvm"
if [ -s "$NVM_DIR/nvm.sh" ]; then
  # shellcheck disable=SC1090
  source "$NVM_DIR/nvm.sh"
  nvm use default >/dev/null 2>&1 || true
fi

# Source ROS 2 Humble + CycloneDDS + Unitree Go2 workspaces
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
set +u
[ -f /opt/ros/humble/setup.bash ] && source /opt/ros/humble/setup.bash
[ -f "$HOME/ros2_ws/install/setup.bash" ] && source "$HOME/ros2_ws/install/setup.bash"
[ -f "$SCRIPT_DIR/../maq-volume/install/setup.bash" ] && source "$SCRIPT_DIR/../maq-volume/install/setup.bash"
[ -f "$SCRIPT_DIR/../go2_sim_ws/install/setup.bash" ] && source "$SCRIPT_DIR/../go2_sim_ws/install/setup.bash"
set -u

echo "Starting MAQs backend (profile=$PROFILE) on http://localhost:8000 ..."
(
  cd "$SCRIPT_DIR/backend"
  MAQS_ROS_PROFILE="$PROFILE" uvicorn app:app --host 0.0.0.0 --port 8000
) &
BACKEND_PID=$!

trap 'kill "$BACKEND_PID" 2>/dev/null || true' EXIT INT TERM

echo "Starting MAQs frontend on http://localhost:5173 ..."
cd "$SCRIPT_DIR/frontend"
npm run dev -- --host 0.0.0.0 --port 5173
