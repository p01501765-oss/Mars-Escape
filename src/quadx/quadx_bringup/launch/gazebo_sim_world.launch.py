#!/usr/bin/env python3
"""
QuadX Robot Complete Simulation Launch File

Launches Gazebo Fortress simulation with RViz visualization and optional joystick control.

Usage:
    # Full simulation with RViz
    ros2 launch quadx_bringup gazebo_sim_world.launch.py

    # Simulation only (no RViz)
    ros2 launch quadx_bringup gazebo_sim_world.launch.py rviz:=false

    # With joystick teleop
    ros2 launch quadx_bringup gazebo_sim_world.launch.py joy:=true

    # Custom world file
    ros2 launch quadx_bringup gazebo_sim_world.launch.py world:=custom.sdf
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    # Package directories
    pkg_quadx_gazebo = get_package_share_directory('quadx_gazebo')
    pkg_quadx_description = get_package_share_directory('quadx_description')
    pkg_quadx_controller = get_package_share_directory('quadx_controller')

    # Launch arguments
    rviz = LaunchConfiguration('rviz')
    joy = LaunchConfiguration('joy')
    use_sim_time = LaunchConfiguration('use_sim_time')

    declare_rviz = DeclareLaunchArgument(
        name='rviz',
        default_value='true',
        description='Launch RViz for visualization'
    )

    declare_joy = DeclareLaunchArgument(
        name='joy',
        default_value='true',
        description='Launch joystick teleop'
    )

    declare_use_sim_time = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='true',
        description='Use simulation clock'
    )

    # Gazebo simulation launch
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(pkg_quadx_gazebo, 'launch', 'gazebo.launch.py')
        ]),
        launch_arguments={
            'use_sim_time': use_sim_time,
        }.items()
    )

    # RViz display launch (conditional)
    rviz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(pkg_quadx_description, 'launch', 'display.launch.py')
        ]),
        launch_arguments={
            'use_sim_time': use_sim_time,
        }.items(),
        condition=IfCondition(rviz)
    )

    # Joy teleop launch (conditional)
    joy_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(pkg_quadx_controller, 'launch', 'joy_teleop.launch.py')
        ]),
        launch_arguments={
            'use_sim_time': use_sim_time,
        }.items(),
        condition=IfCondition(joy)
    )

    return LaunchDescription([
        declare_rviz,
        declare_joy,
        declare_use_sim_time,
        gazebo_launch,
        rviz_launch,
        joy_launch,
    ])
