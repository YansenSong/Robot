#!/usr/bin/env bash
# MID-360s 内置 IMU 建图，或在已有建图会话中打开 RViz。
source "$(dirname "${BASH_SOURCE[0]}")/sensor_env.bash"

nodes="$(ros2 node list --no-daemon --spin-time 1)"
if grep -Eq "^/(laserMapping|better_fastlio2)$" <<< "$nodes"; then
    echo "检测到建图节点，保留当前地图，仅打开 RViz。"
    exec rviz2 -d "$root/src/bringup/vehicle_bringup/config/mapping.rviz"
fi

require_livox
args=("lidar_config:=$lidar_config" "imu_source:=${MAPPING_IMU:-internal}"
      "start_driver:=false" "loop_closure:=${MAPPING_LOOP_CLOSURE:-false}"
      "use_rviz:=${MAPPING_RVIZ:-true}")
if [[ -n "${IMU_PORT:-}" ]]; then
    args+=("imu_port:=$IMU_PORT")
fi
exec ros2 launch vehicle_bringup mapping.launch.py "${args[@]}"
