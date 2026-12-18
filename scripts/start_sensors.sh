#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/sensor_env.bash"

port="${ULTRASONIC_PORT:-/dev/ttyACM0}"
nodes="$(ros2 node list --no-daemon --spin-time 1)"
if grep -Eq '^/(livox_driver_node|s21c_ultrasonic)$' <<< "$nodes"; then
    echo "检测到已有雷达节点，请先停止原驱动，避免重复读取。" >&2
    exit 1
fi
if [[ ! -r "$port" ]]; then
    echo "暂时无法读取 $port，请检查连接和权限。超声波节点将自动重试。" >&2
fi
exec ros2 launch vehicle_bringup sensors.launch.py "config_file:=$lidar_config" "port:=$port"
