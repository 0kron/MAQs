#!/usr/bin/env bash
set -eo pipefail
export IGN_IP="${IGN_IP:-127.0.0.1}"
cd "$(dirname "$0")"
world_args=()
gz_args=()
mode=auto
for arg in "$@"; do
  case "$arg" in
    --free|--cad) world_args+=("$arg") ;;
    --gui) mode=desktop ;;
    --web) mode=web ;;
    -s|--server-only) mode=server; gz_args+=(-s) ;;
    *) gz_args+=("$arg") ;;
  esac
done

echo "Preparing Go2 arm simulation…"
if [[ $mode == auto || $mode == desktop ]]; then
  if ! timeout -k 1 3 xdpyinfo >/dev/null 2>&1; then
    if [[ $mode == desktop ]]; then
      echo "X display unavailable. Check WSLg or use bash run.sh --web." >&2
      exit 1
    fi
    echo "Desktop unavailable. Switching to the live Gazebo browser view."
    mode=web
  fi
fi
if [[ $mode == web ]]; then
  unset GALLIUM_DRIVER MESA_GL_VERSION_OVERRIDE MESA_D3D12_DEFAULT_ADAPTER_NAME
  exec python3 live.py "${world_args[@]}"
fi

scratch=$(mktemp -d)
trap 'rm -f "$scratch/scene.sdf" "$scratch/gui.config"; rmdir "$scratch"' EXIT
if [[ $mode != server ]]; then
  # Mirror this laptop's interactive WSL settings even in non-login launches.
  # Only apply the Mesa override to the tested NVIDIA D3D12 path.
  if [[ -e /dev/dxg && ${LIBGL_ALWAYS_SOFTWARE:-0} != 1 ]] && command -v glxinfo >/dev/null; then
    renderer=$(MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA GALLIUM_DRIVER=d3d12 \
      timeout 4 glxinfo -B 2>/dev/null | grep 'OpenGL renderer string' || true)
    if [[ $renderer == *"D3D12 (NVIDIA"* ]]; then
      export GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
      export MESA_GL_VERSION_OVERRIDE="${MESA_GL_VERSION_OVERRIDE:-4.5}"
      echo "Ogre2 • ${renderer#*: }"
    fi
  fi
  if [[ ${LIBGL_ALWAYS_SOFTWARE:-0} == 1 ]]; then
    unset GALLIUM_DRIVER MESA_GL_VERSION_OVERRIDE MESA_D3D12_DEFAULT_ADAPTER_NAME
    echo "Software rendering requested. Camera navigation may be slower."
  fi
  gz_args+=(--render-engine-gui ogre2)
  # Frame the arm without modifying the user's global layout.
  if [[ " $* " != *" --gui-config"* ]]; then
    for config in "$HOME/.ignition/gazebo/6/gui.config" /usr/share/ignition/ignition-gazebo6/gui.config; do
      if [[ -r $config ]]; then
        sed 's|<camera_pose>[^<]*</camera_pose>|<camera_pose>1.04 -1.57 0.93 0 0.235 2.096</camera_pose>|' \
          "$config" > "$scratch/gui.config"
        gz_args+=(--gui-config "$scratch/gui.config")
        break
      fi
    done
  fi
  if timeout 4 ign service -l | grep -Fx /world/workbench/scene/info >/dev/null; then
    echo "Connecting to the running workbench. Stop its server first to change model or base mode."
    ign gazebo -g "${gz_args[@]}"
    exit
  fi
fi
python3 world.py "${world_args[@]}" "$scratch/scene.sdf"
ign gazebo -r "$scratch/scene.sdf" "${gz_args[@]}"
