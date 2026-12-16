#!/usr/bin/env bash
# Start the first workflow step: map the Gazebo factory world with native MID-360 and better_fastlio2.

# ROS 2 setup scripts intentionally read optional, unset environment variables.
set -eo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WORLD_FILE="$PROJECT_DIR/src/simulation/gazebo/worlds/factory/factory1.world"

if [[ ! -f "$PROJECT_DIR/install/setup.bash" ]]; then
  echo "Workspace is not built. Run: colcon build --symlink-install" >&2
  exit 1
fi
if [[ ! -f "$WORLD_FILE" ]]; then
  echo "World file not found: $WORLD_FILE" >&2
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

echo "Starting factory1.world mapping with better_fastlio2..."
echo "Session files will be written to: $PROJECT_DIR/maps/YYYYMMDD_HHMMSS/"

# Default to the factory world; an explicit world:=... argument still wins.
launch_args=("$@")
has_world=false
for arg in "$@"; do
  if [[ "$arg" == world:=* ]]; then
    has_world=true
    break
  fi
done
if [[ "$has_world" == false ]]; then
  launch_args+=("world:=$WORLD_FILE")
fi

# Launch owns both the mapping windows and the separate keyboard terminal.
exec ros2 launch robot_bringup mapping.launch.py "${launch_args[@]}"
