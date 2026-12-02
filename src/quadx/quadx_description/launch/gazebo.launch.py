#!/usr/bin/python3
"""
ROS 2 Launch file for QuadX (Go2) Quadruped in Gazebo
Using gazebo_ros plugins for joint state and control
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Package directories
    pkg_share = get_package_share_directory('quadx_description')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')

    # Paths
    urdf_file = os.path.join(pkg_share, 'urdf', 'go2_description.urdf')

    # Read URDF file
    with open(urdf_file, 'r') as f:
        robot_description_content = f.read()

    # Launch arguments
    use_sim_time = LaunchConfiguration('use_sim_time')
    world = LaunchConfiguration('world')
    gui = LaunchConfiguration('gui')
    
    declare_use_sim_time = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )
    
    declare_world = DeclareLaunchArgument(
        name='world',
        default_value='',
        description='World file to load'
    )

    declare_gui = DeclareLaunchArgument(
        name='gui',
        default_value='true',
        description='Set to false to run headless'
    )

    # Robot State Publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description_content,
            'use_sim_time': use_sim_time,
        }]
    )

    # Gazebo
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(pkg_gazebo_ros, 'launch', 'gazebo.launch.py')
        ]),
        launch_arguments={
            'world': world,
            'gui': gui,
        }.items()
    )

    # Spawn robot from file
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_entity',
        output='screen',
        arguments=[
            '-entity', 'quadx',
            '-file', urdf_file,
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.5',
        ]
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_world,
        declare_gui,
        gazebo,
        robot_state_publisher_node,
        spawn_entity,
    ])

