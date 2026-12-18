"""Start the MID-360s and S21C without RViz or vehicle control."""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def include(package, filename, **arguments):
    path = PathJoinSubstitution([FindPackageShare(package), 'launch', filename])
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path), launch_arguments=arguments.items())


def generate_launch_description():
    return LaunchDescription([
        include('mid360_bringup', 'mid360.launch.py', xfer_format='1', rviz='false'),
        include('s21c_ultrasonic', 's21c_ultrasonic.launch.py'),
    ])
