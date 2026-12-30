"""MID-360 Gazebo mapping: FAST-LIO owns odom->base_link; EKF TF is off."""
import atexit
import os
import tempfile
import xml.etree.ElementTree as ET
import yaml
from datetime import datetime
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, SetLaunchConfiguration, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def prepare_mapping_world(context):
    source = LaunchConfiguration('world').perform(context)
    if os.path.basename(source) != 'factory.world':
        return []

    tree = ET.parse(source)
    world = tree.find('world')
    shuttles = [
        model for model in world.findall('model')
        if any(os.path.basename(plugin.get('filename', '')) == 'libfactory_shuttle.so'
               for plugin in model.findall('plugin'))
    ]
    if not shuttles:
        return []

    # Remove the geometry too, so stationary shuttles cannot enter the map.
    for model in shuttles:
        world.remove(model)
    directory = tempfile.TemporaryDirectory(prefix='factory_mapping_')
    atexit.register(directory.cleanup)
    path = os.path.join(directory.name, 'factory.world')
    tree.write(path, encoding='utf-8', xml_declaration=True)
    return [SetLaunchConfiguration('world', path)]


def generate_launch_description():
    sim_share = get_package_share_directory('simulation')
    lio_share = get_package_share_directory('better_fastlio2')
    bringup_share = get_package_share_directory('robot_bringup')
    speed_file = os.path.join(bringup_share, "config", "mapping_speed.yaml")
    with open(speed_file, encoding="utf-8") as stream:
        forward = yaml.safe_load(stream)["diff_drive_controller"]["ros__parameters"]["linear.x.max_velocity"]
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('keyboard', default_value=LaunchConfiguration('gui'),
                              choices=['true', 'false'],
                              description='Open a GNOME Terminal for keyboard driving after IMU initialization'),
        DeclareLaunchArgument('world', description='Path to the Gazebo world file'),
        OpaqueFunction(function=prepare_mapping_world),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        # Included launch arguments share this context. Capture the outer
        # setting before Gazebo disables its own separate robot-view RViz.
        SetLaunchConfiguration('mapping_use_rviz', LaunchConfiguration('use_rviz')),
        DeclareLaunchArgument('software_stop_state_file', default_value=os.path.expanduser('~/.ros/software_stop.json')),
        DeclareLaunchArgument('mapping_config', default_value=os.path.join(lio_share, 'config', 'mid360_sim.yaml')),
        DeclareLaunchArgument('loop_closure', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('map_directory', default_value=os.path.join(
            os.getcwd(), 'maps', datetime.now().strftime('%Y%m%d_%H%M%S'))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(sim_share, 'launch', 'gazebo.launch.py')), launch_arguments={
                'publish_ekf_tf': 'false', 'use_rviz': 'false',
                "controller_override": speed_file,
                'world': LaunchConfiguration('world'), 'gui': LaunchConfiguration('gui'), 'xfer_format': '1', 'publish_freq': '10.0',
            }.items()),
        Node(package='robot_bringup', executable='body_filter.py', output='screen',
             parameters=[{'use_sim_time': True, 'simulation_floor': True}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(lio_share, 'launch', 'mapping_mid360.launch.py')), launch_arguments={
                'config': LaunchConfiguration('mapping_config'),
                'use_sim_time': 'true', 'output_dir': LaunchConfiguration('map_directory'),
                'loop_closure': LaunchConfiguration('loop_closure'),
            }.items()),
        Node(package='vehicle_control', executable='cmd_vel_mux.py', name='cmd_vel_mux',
             parameters=[{'use_sim_time': True, "manual_forward": forward, 'software_stop_state_file': LaunchConfiguration('software_stop_state_file')}], output='screen'),
        # Mapping's optimized world and odom share an origin. Loop correction
        # may jump odom; use this workflow for mapping, not navigation control.
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
             parameters=[{'use_sim_time': True}], output='screen'),
        # Let Gazebo create its window first so it does not cover RViz.
        TimerAction(period=4.0, actions=[
            Node(package='rviz2', executable='rviz2',
                 condition=IfCondition(LaunchConfiguration('mapping_use_rviz')),
                 arguments=['-d', os.path.join(bringup_share, 'rviz', 'mapping_mid360.rviz')],
                 parameters=[{'use_sim_time': True}], output='screen'),
        ]),
        # GNOME Terminal runs outside the launch process group. The keyboard
        # node tracks this PID and waits for /Odometry before accepting keys.
        TimerAction(period=6.0, actions=[
            ExecuteProcess(
                condition=IfCondition(LaunchConfiguration('keyboard')),
                cmd=['gnome-terminal', '--window', '--title=FAST-LIO2 | Keyboard control', '--',
                     'env', f'MAPPING_LAUNCH_PID={os.getpid()}',
                     'ros2', 'run', 'vehicle_control', 'arrow_key_control.py',
                     "--ros-args", "-p", f"max_linear:={forward}"],
                output='screen'),
        ]),
    ])
