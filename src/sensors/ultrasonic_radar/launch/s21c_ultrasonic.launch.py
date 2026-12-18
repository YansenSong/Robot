from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'port', default_value='/dev/ttyACM0',
            description='Serial device for the S21C ultrasonic sensor',
        ),
        Node(
            package='s21c_ultrasonic',
            executable='s21c_ultrasonic_node',
            parameters=[{'port': LaunchConfiguration('port')}],
            output='screen',
        ),
    ])
