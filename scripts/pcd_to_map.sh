#!/usr/bin/env bash
# Convert a mapping GlobalMap.pcd into map.pgm + map.yaml + map.bundle.json.
# Usage: bash scripts/pcd_to_map.sh <maps/relative-directory>

set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MAPS_DIR="$PROJECT_DIR/maps"
CONVERTER="$PROJECT_DIR/third_party/pcd2pgm/build/pcd2gridmap"

if [[ ! -x "$CONVERTER" ]]; then
  echo "PCD converter is not built. Build it first:" >&2
  echo "  cmake -S third_party/pcd2pgm -B third_party/pcd2pgm/build" >&2
  echo "  cmake --build third_party/pcd2pgm/build" >&2
  exit 1
fi

if [[ $# -ne 1 ]]; then
  echo "Usage: bash scripts/pcd_to_map.sh <maps/relative-directory>" >&2
  echo "Example: bash scripts/pcd_to_map.sh maps/mini" >&2
  exit 1
fi

if [[ "$1" = /* ]]; then
  echo "Map directory must be relative to the project, for example: maps/mini" >&2
  exit 1
fi

MAP_DIR="$(realpath -m "$PROJECT_DIR/$1")"
if [[ "$MAP_DIR" != "$MAPS_DIR"/* || ! -f "$MAP_DIR/GlobalMap.pcd" ]]; then
  echo "No GlobalMap.pcd found. Save a mapping result first." >&2
  exit 1
fi

# Generate all three files together before replacing an existing navigation map.
# A hard link keeps the source PCD alongside the staged YAML without copying it.
stage="$(mktemp -d "$MAP_DIR/.pcd_to_map.XXXXXXXX")"
trap 'rm -f -- "$stage"/{GlobalMap.pcd,map.pgm,map.yaml,map.bundle.json}; rmdir -- "$stage"' EXIT
ln -- "$MAP_DIR/GlobalMap.pcd" "$stage/GlobalMap.pcd"

set +u
source /opt/ros/humble/setup.bash
set -u
echo "Converting: $MAP_DIR/GlobalMap.pcd"
"$CONVERTER" "$stage/GlobalMap.pcd" -o "$stage/map"
/usr/bin/python3 "$PROJECT_DIR/src/extension/mission_manager/mission_manager/map_bundle.py" \
  --map-yaml "$stage/map.yaml" --globalmap-pcd "$stage/GlobalMap.pcd" --from-converter

for file in map.pgm map.yaml map.bundle.json; do
  mv -fT -- "$stage/$file" "$MAP_DIR/$file"
done
echo "Saved: $MAP_DIR/{map.pgm,map.yaml,map.bundle.json}"
