set -eo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "/opt/ros/${ROS2_DISTRO:-humble}/setup.bash"
livox_setup="${LIVOX_WS:-$HOME/livox_ws}/install/local_setup.bash"
if [[ -f "$livox_setup" ]]; then
    source "$livox_setup"
fi
source "$root/install/setup.bash"
export ACKERMANN_ROBOT_WS="$root" ROBOT_MODE=hardware
lidar_config="${MID360_CONFIG:-${LIDAR_CONFIG:-$root/src/sensors/lidar/config/MID360s_config.json}}"

require_livox() {
    if [[ "$(ros2 topic type /livox/lidar --no-daemon --spin-time 2)" != livox_ros_driver2/msg/CustomMsg ]] ||
       ! ros2 topic info /livox/lidar --no-daemon | grep -Eq '^Publisher count: [1-9]'; then
        echo "未检测到 Livox CustomMsg 发布者，请先运行 ./scripts/start_sensors.sh 并等待雷达就绪。" >&2
        exit 1
    fi
}
