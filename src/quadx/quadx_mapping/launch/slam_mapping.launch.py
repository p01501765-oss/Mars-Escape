#!/usr/bin/env python3
"""
SLAM Mapping Launch for QuadX Robot

Launches SLAM Toolbox for mapping with the quadx robot.
Use with testbed_world or any simulation environment.

Usage:
    # Start mapping
    ros2 launch quadx_mapping slam_mapping.launch.py
    
    # Save map when done
    ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap "{name: {data: testbed_map}}"
    
    # Or use CLI helper
    ros2 run quadx_mapping save_map testbed_map
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Packages
    pkg_quadx_mapping = get_package_share_directory('quadx_mapping')
    
    # Launch arguments
    use_sim_time = LaunchConfiguration('use_sim_time')
    slam_params_file = LaunchConfiguration('slam_params_file')
    
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time'
    )
    
    declare_slam_params_file = DeclareLaunchArgument(
        'slam_params_file',
        default_value=os.path.join(pkg_quadx_mapping, 'config', 'slam_toolbox_params.yaml'),
        description='Full path to SLAM Toolbox params file'
    )
    
    # SLAM Toolbox node (async mode for real-time mapping)
    slam_toolbox_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            slam_params_file,
            {'use_sim_time': use_sim_time}
        ]
    )
    
    return LaunchDescription([
        declare_use_sim_time,
        declare_slam_params_file,
        slam_toolbox_node,
    ])
