#!/usr/bin/env python3
"""Launch file for the simulation environment."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('jazzy_robot')

    xacro_file = os.path.join(pkg_share, 'urdf', 'jazzy_wheeled_robot.urdf.xacro')
    world_file = os.path.join(pkg_share, 'worlds', 'world.sdf')
    bridge_cfg = os.path.join(pkg_share, 'config', 'gz_bridge.yaml')
    apriltag_cfg = os.path.join(pkg_share, 'config', 'tags.yaml')
    rviz_cfg = os.path.join(pkg_share, 'rviz', 'view.rviz')

    fuel_cache = os.environ.get('GZ_FUEL_CACHE_PATH') or os.path.expanduser('~/.gz/fuel')
    # Hydrant mesh refers to its textures by basename.
    hydrant_textures = os.path.join(
        fuel_cache, 'fuel.gazebosim.org', 'openrobotics', 'models',
        'fire hydrant', '3', 'materials', 'textures',
    )

    robot_xml = Command(['xacro ', xacro_file])
    robot_description = ParameterValue(robot_xml, value_type=str)

    # Gazebo Harmonic
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': ['-r ', LaunchConfiguration('gz_mode'), ' ', world_file]}.items(),
    )

    # Robot State Publisher
    robot_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    # Spawn robot into Gazebo
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'jazzy_wheeled_robot',
            '-string', robot_xml,
            '-x', '0.0', '-y', '0.0', '-z', '0.02',
        ],
        output='screen',
    )

    # ROS to Gazebo Bridge (clock & camera)
    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_cfg, 'use_sim_time': True}],
        output='screen',
    )

    # ros2_control Spawners 
    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen',
    )
    diff_drive_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['diff_drive_controller', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    def after_spawn(event, _context):
        if event.returncode != 0:
            return [LogInfo(msg=f'Robot creation failed with status {event.returncode}')]
        return [joint_state_broadcaster, diff_drive_spawner]

    spawn_controllers = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_robot,
            on_exit=after_spawn,
        )
    )

    # AprilTag ROS 2 Node
    apriltag_node = Node(
        package='apriltag_ros',
        executable='apriltag_node',
        name='apriltag',
        parameters=[apriltag_cfg, {'use_sim_time': True}],
        remappings=[
            ('image_rect', '/camera/image_raw'),
            ('camera_info', '/camera/camera_info'),
        ],
        output='screen',
    )

    # RViz2
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        condition=IfCondition(LaunchConfiguration('rviz')),
        arguments=['-d', rviz_cfg] if os.path.exists(rviz_cfg) else [],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('gz_mode', default_value=''),
        DeclareLaunchArgument('rviz', default_value='true'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(pkg_share, 'models')),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', hydrant_textures),
        gz_sim,
        robot_state_pub,
        spawn_controllers,
        spawn_robot,
        gz_bridge,
        apriltag_node,
        rviz_node,
    ])