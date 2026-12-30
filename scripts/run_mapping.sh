#!/usr/bin/env bash
# Map a selected Gazebo world with native MID-360 and better_fastlio2.

# ROS 2 setup scripts intentionally read optional, unset environment variables.
set -eo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$PROJECT_DIR/scripts/gazebo_world.sh"

usage() {
  echo "用法: bash scripts/run_mapping.sh <场景名或 .world 文件路径> [ROS 启动参数...]"
  echo "示例: bash scripts/run_mapping.sh mini loop_closure:=true"
  list_gazebo_worlds
}

world=""
launch_args=()
while (( $# )); do
  case "$1" in
    -h|--help) usage; exit 0 ;;
    --world) shift; value="${1:-}" ;;
    world:=*) value="${1#world:=}" ;;
    *:=*|--*) launch_args+=("$1"); shift; continue ;;
    *) value="$1" ;;
  esac
  if [[ -z "$value" || -n "$world" ]]; then
    echo "请指定且只指定一个 Gazebo 场景。" >&2
    usage >&2
    exit 2
  fi
  world="$value"
  shift
done
if [[ -z "$world" ]]; then
  usage >&2
  exit 2
fi

WORLD_FILE="$(resolve_gazebo_world "$world")"

if [[ ! -f "$PROJECT_DIR/install/setup.bash" ]]; then
  echo "Workspace is not built. Run: colcon build --symlink-install" >&2
  exit 1
fi
cd "$PROJECT_DIR"
source /opt/ros/humble/setup.bash
source "$PROJECT_DIR/install/setup.bash"

# Gazebo Classic creates a GLX context even with gui:=false.
# Respect explicit renderer settings and leave healthy GPU setups alone.
if [[ -z "${__GLX_VENDOR_LIBRARY_NAME:-}" && -z "${LIBGL_ALWAYS_SOFTWARE:-}" ]] &&
   command -v nvidia-smi >/dev/null &&
   ! timeout 5 nvidia-smi -L >/dev/null 2>&1; then
  echo "NVIDIA driver check failed. Using Mesa software rendering for this session." >&2
  export __GLX_VENDOR_LIBRARY_NAME=mesa
  export LIBGL_ALWAYS_SOFTWARE=1
fi

echo "Starting $WORLD_FILE mapping with better_fastlio2..."
echo "Session files will be written to: $PROJECT_DIR/maps/YYYYMMDD_HHMMSS/"

exec ros2 launch robot_bringup mapping.launch.py "world:=$WORLD_FILE" "${launch_args[@]}"
