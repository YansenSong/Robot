# Shared by the mapping and navigation launchers.
WORLD_DIR="$PROJECT_DIR/src/simulation/gazebo/worlds"

list_gazebo_worlds() {
  echo "可用场景:"
  find "$WORLD_DIR" -type f -name '*.world' -printf '  %f\n' | sed 's/\.world$//' | sort
}

resolve_gazebo_world() {
  local world="$1" WORLD_FILE
  local -a matches
  # Resolve paths before changing to the workspace directory.
  if [[ "$world" == */* || -f "$world" ]]; then
    WORLD_FILE="$world"
  else
    matches=("$WORLD_DIR"/*/"${world%.world}.world")
    if (( ${#matches[@]} != 1 )); then
      echo "场景重名，请使用完整路径: $world" >&2
      return 2
    fi
    WORLD_FILE="${matches[0]}"
  fi
  if [[ ! -f "$WORLD_FILE" || ! -r "$WORLD_FILE" ]]; then
    echo "找不到或无法读取场景: $world" >&2
    list_gazebo_worlds >&2
    return 2
  fi
  realpath "$WORLD_FILE"
}
