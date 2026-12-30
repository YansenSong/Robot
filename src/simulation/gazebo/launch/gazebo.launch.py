# gazebo.launch.py
import os
import xml.etree.ElementTree as ET
import xacro
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, OpaqueFunction, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    control_share = get_package_share_directory('vehicle_control')
    simulation_share = get_package_share_directory('simulation')

    publish_ekf_tf_arg = DeclareLaunchArgument(
        'publish_ekf_tf',
        default_value='true',
        description='Publish odom -> base_link from EKF (disable when localization owns this TF)',
    )
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Start the robot RViz instance',
    )
    gui_arg = DeclareLaunchArgument(
        'gui',
        default_value='true',
        description='Start the Gazebo classic GUI',
    )

    xfer_format_arg = DeclareLaunchArgument(
        'xfer_format', default_value='1', choices=['0', '1'],
        description='Official Livox format on /livox/lidar: 1=CustomMsg, 0=PointCloud2',
    )
    publish_freq_arg = DeclareLaunchArgument(
        'publish_freq', default_value='10.0', choices=['5.0', '10.0', '20.0', '50.0'],
        description='Livox cloud publish frequency in simulation time; firing rate stays 200k/s',
    )

    # 1. 解析 URDF (XACRO)
    xacro_file = os.path.join(simulation_share, 'robot', 'turtlebot4', 'robot.xacro')

    world_file_path = os.path.join(simulation_share, 'gazebo', 'worlds', 'mini', 'mini.world')

    world_arg = DeclareLaunchArgument('world', default_value=world_file_path)

    # 设置 GAZEBO_MODEL_PATH 环境变量
    # Keep Gazebo's standard model path and add this package's parent.
    pkg_share_env = os.pathsep + os.path.dirname(simulation_share)
    if 'GAZEBO_MODEL_PATH' in os.environ:
        os.environ['GAZEBO_MODEL_PATH'] += pkg_share_env
    else:
        os.environ['GAZEBO_MODEL_PATH'] = "/usr/share/gazebo-11/models" + pkg_share_env

    os.environ['GAZEBO_MODEL_PATH'] = os.pathsep.join([
        os.path.join(simulation_share, 'gazebo', 'models'),
        os.environ['GAZEBO_MODEL_PATH'],
    ])

    # 2. 启动 Robot State Publisher
    def state_publisher(context):
        doc = xacro.process_file(xacro_file, mappings={
            'simulation': 'true',
            "controller_override": LaunchConfiguration("controller_override").perform(context),
            'xfer_format': LaunchConfiguration('xfer_format').perform(context),
            'publish_freq': LaunchConfiguration('publish_freq').perform(context),
        })
        # gazebo_ros2_control passes this string through a CLI parameter.
        # XML comments containing ': ' break its YAML parser. Serialize XML
        # without comments/indentation, retaining all actual model elements.
        root = ET.fromstring(doc.toxml())
        for element in root.iter():
            if element.text is not None and not element.text.strip(): element.text = None
            if element.tail is not None and not element.tail.strip(): element.tail = None
        description = ET.tostring(root, encoding='unicode')
        return [Node(package='robot_state_publisher', executable='robot_state_publisher',
                     name='robot_state_publisher', output='screen',
                     parameters=[{'use_sim_time': True, 'robot_description': description}])]
    robot_state_publisher = OpaqueFunction(function=state_publisher)

    # 3. 启动 Gazebo
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('gazebo_ros'),
                'launch',
                'gazebo.launch.py'
            ])
        ]),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'verbose': 'true',
            'pause': 'false',
            'initial_sim_time': '0.0',
            'gui': LaunchConfiguration('gui'),
        }.items()
    )
    
    # 4. 在 Gazebo 中生成机器人模型
    spawn_entity = Node(
        package='simulation', executable='spawn_robot.py', output='screen',
        parameters=[{'use_sim_time': True, 'entity': 'turtlebot4', 'spawn_z': 0.01,
                     'spawn_y': ParameterValue(LaunchConfiguration('spawn_y'), value_type=float)}],
    )

    # ================= NEW: 加载 ROS 2 Controllers =================
    
    # 加载关节状态广播器 (负责发布 /joint_states)
    load_joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
        output="screen"
    )

    # 加载差速控制器 (负责底盘运动)
    load_diff_drive_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["diff_drive_controller", "--controller-manager", "/controller_manager"],
        output="screen"
    )

    # ================= EKF 融合 (轮式里程计 + IMU → odom→base_link TF) =================
    ekf_config_path = os.path.join(control_share, 'config', 'ekf_config.yaml')
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            ekf_config_path,
            {
                'use_sim_time': True,
                'publish_tf': ParameterValue(
                    LaunchConfiguration('publish_ekf_tf'), value_type=bool),
            },
        ],
        remappings=[('/odometry/filtered', '/odometry/filtered')],
    )

    # ================= RViz =================
    rviz_config_file = os.path.join(simulation_share, 'robot', 'rviz', 'turtlebot4_model.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    def after_spawn(event, context):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason='Robot insertion failed'))]
        return [load_joint_state_broadcaster]

    # ================= 返回 Launch Description =================
    return LaunchDescription([
        publish_ekf_tf_arg,
        use_rviz_arg,
        gui_arg,
        world_arg,
        DeclareLaunchArgument('spawn_y', default_value='0.0'),
        xfer_format_arg,
        publish_freq_arg,
        DeclareLaunchArgument("controller_override", default_value=""),
        robot_state_publisher,
        gazebo_launch,
        spawn_entity,

        # 使用事件处理器确保控制器在模型生成后启动
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=spawn_entity,
                on_exit=after_spawn,
            )
        ),

        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=load_joint_state_broadcaster,
                on_exit=[load_diff_drive_controller],
            )
        ),

        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=load_diff_drive_controller,
                on_exit=[ekf_node],
            )
        ),

        rviz_node,
    ])
