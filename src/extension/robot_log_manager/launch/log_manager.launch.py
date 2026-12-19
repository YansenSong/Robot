from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = get_package_share_directory("robot_log_manager") + "/config/log_config.yaml"
    return LaunchDescription([
        Node(package="robot_log_manager", executable="robot_log_manager",
             parameters=[config], respawn=True, respawn_delay=10.0, output="screen")
    ])
