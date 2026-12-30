#!/bin/bash
# FAST-LIO2 prior-map localization + Nav2 Smac 全局规划 + NeuPAN 导航
#
# 前置: 需先用 better_fastlio2 建好 GlobalMap.pcd + 转为 map.pgm/map.yaml
#
# 用法:
#   终端 1: bash scripts/nav_fastlio2_neupan.sh <maps/地图目录> <场景名或 .world 文件路径> [--inspection-adapter=external|fixture]
#   终端 2: bash scripts/run_neupan.sh

set -eo pipefail

PROJECT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
MAPS_DIR="$PROJECT_DIR/maps"

source "$PROJECT_DIR/scripts/gazebo_world.sh"

usage() {
    echo "用法: bash scripts/nav_fastlio2_neupan.sh <maps/地图目录> <场景名或 .world 文件路径> [--inspection-adapter=external|fixture]"
    echo "示例: bash scripts/nav_fastlio2_neupan.sh maps/mini mini"
    list_gazebo_worlds
}

if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
    usage
    exit 0
fi
if (( $# < 2 )); then
    usage >&2
    exit 2
fi
map_path="$1"
shift
world=""
INSPECTION_MODE=""
while (( $# )); do
    case "$1" in
        --inspection-adapter=external|--inspection-adapter=fixture)
            if [[ -n "$INSPECTION_MODE" ]]; then usage >&2; exit 2; fi
            INSPECTION_MODE="${1#*=}"
            shift
            continue ;;
        --world) shift; value="${1:-}" ;;
        world:=*) value="${1#world:=}" ;;
        -*) usage >&2; exit 2 ;;
        *) value="$1" ;;
    esac
    if [[ -z "$value" || -n "$world" ]]; then usage >&2; exit 2; fi
    world="$value"
    shift
done
if [[ -z "$world" ]]; then usage >&2; exit 2; fi
WORLD_FILE="$(resolve_gazebo_world "$world")"

if [[ "$INSPECTION_MODE" == "fixture" && "${ROBOT_MODE:-}" != "simulation" ]]; then
    echo "Fixture requires ROBOT_MODE=simulation" >&2
    exit 1
fi

if [[ "$map_path" = /* ]]; then
    echo "Map directory must be relative to the project, for example: maps/mini" >&2
    exit 1
fi

MAP_DIR="$(realpath -m "$PROJECT_DIR/$map_path")"
if [[ "$MAP_DIR" != "$MAPS_DIR"/* ]]; then
    echo "Map directory must be under maps/, for example: maps/mini" >&2
    exit 1
fi

for required_file in GlobalMap.pcd map.pgm map.yaml; do
    if [[ ! -s "$MAP_DIR/$required_file" ]]; then
        echo "缺少或为空的导航地图文件: $MAP_DIR/$required_file" >&2
        exit 1
    fi
done
if [[ ! -f "$MAP_DIR/map.bundle.json" ]]; then
    echo "缺少 2D/3D 地图配对清单: $MAP_DIR/map.bundle.json" >&2
    echo "请先加载该 2D 地图，核对 FAST-LIO2 点云来源，再用 map_bundle_manifest 生成清单。" >&2
    exit 1
fi
source "$PROJECT_DIR/install/setup.bash"

required_packages=(robot_bringup nav_status mission_manager area_rules better_fastlio2)
if [[ -n "$INSPECTION_MODE" ]]; then
    required_packages+=(inspection_adapter)
fi
for required_package in "${required_packages[@]}"; do
    if ! ros2 pkg prefix "$required_package" >/dev/null 2>&1; then
        echo "缺少 ROS 包 $required_package。请先在项目根目录构建并重新加载环境：" >&2
        echo "  source /opt/ros/humble/setup.bash" >&2
        echo "  colcon build --packages-up-to robot_bringup mission_manager inspection_adapter area_rules" >&2
        echo "  source install/setup.bash" >&2
        exit 1
    fi
done

inspection_args=()
if [[ -n "$INSPECTION_MODE" ]]; then
    inspection_args=(enable_inspection_adapter:=true "inspection_provider_mode:=$INSPECTION_MODE")
fi

echo ""
echo "=============================================="
echo "  Gazebo: $WORLD_FILE"
echo "  地图: $MAP_DIR"
echo "  即将启动 FAST-LIO2 定位 + Nav2 Smac 全局规划"
echo "  NeuPAN 在另一个终端启动:"
echo "    cd $PROJECT_DIR"
echo "    bash scripts/run_neupan.sh"
echo "  网页相机需要 UI 后端与 web_video_server，在第三个终端启动:"
echo "    bash scripts/run_robotpilot.sh"
echo "=============================================="

spawn_y=0.0
if [[ "$WORLD_FILE" == "$WORLD_DIR/factory/factory.world" ]]; then
    # North cross aisle, clear of the shuttle running along y=33.35.
    spawn_y=37.0
    echo "Factory 初始位姿 (RobotPilot): x=0 m, y=$spawn_y m, yaw=0° (+X)"
fi

exec ros2 launch robot_bringup navigation_sim.launch.py \
    spawn_y:="$spawn_y" \
    world:="$WORLD_FILE" \
    map:="$MAP_DIR/map.yaml" \
    map_pgm:="$MAP_DIR/map.pgm" \
    globalmap_pcd:="$MAP_DIR/GlobalMap.pcd" \
    "${inspection_args[@]}"
