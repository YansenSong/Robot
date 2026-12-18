#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/sensor_env.bash"
map_dir="${1:?请指定地图目录，如 maps/my_map}"
[[ "$map_dir" == /* ]] || map_dir="$root/$map_dir"
if [[ -f "$map_dir" ]]; then
    map_dir="$(dirname "$map_dir")"
fi
for file in map.yaml map.pgm GlobalMap.pcd; do
    if [[ ! -f "$map_dir/$file" ]]; then
        echo "缺少导航地图文件 $map_dir/$file" >&2
        exit 1
    fi
done
require_livox
exec ros2 launch nav_neupan_bringup navigation.launch.py \
    "project_dir:=$root" "vehicle_config:=${VEHICLE_CONFIG:-$root/config/vehicle.yaml}" \
    "map:=$map_dir/map.yaml" "map_pgm:=$map_dir/map.pgm" "globalmap_pcd:=$map_dir/GlobalMap.pcd" \
    start_hardware:=true enable_lidar:=false enable_imu:=true \
    "imu_port:=${IMU_PORT:-/dev/ttyUSB0}" "imu_sensor_id:=${IMU_SENSOR_ID:-1}" \
    "imu_params_file:=${IMU_PARAMS_FILE:-$root/src/sensors/imu_lpms/config/lpms_ig1_rs232_calibration.yaml}" \
    "bridge_params_file:=$root/src/control/motion_interface/config/bridge_params.yaml" \
    "status_params_file:=$root/src/control/motion_interface/config/status_params.yaml" \
    "use_rviz:=${NAVIGATION_RVIZ:-true}"
