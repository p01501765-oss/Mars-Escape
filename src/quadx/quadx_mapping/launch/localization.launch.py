#!/usr/bin/env python3
"""
Localization Launch for QuadX Robot

Launches SLAM Toolbox in localization mode using a pre-saved map.

Usage:
    ros2 launch quadx_mapping localization.launch.py map:=testbed_map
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
    pkg_quadx_gazebo = get_package_share_directory('quadx_gazebo')
    
    # Launch arguments
    use_sim_time = LaunchConfiguration('use_sim_time')
    map_file = LaunchConfiguration('map_file')
    
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time'
    )
    
    declare_map_file = DeclareLaunchArgument(
        'map',
        default_value='testbed_map',
        description='Map name (without extension, stored in quadx_gazebo/maps/)'
    )
    
    # Localization params (different from mapping)
    localization_params = {
        'use_sim_time': use_sim_time,
        'odom_frame': 'odom',
        'map_frame': 'map',
        'base_frame': 'base_link',
        'scan_topic': '/scan',
        'mode': 'localization',
        'map_file_name': os.path.join(pkg_quadx_gazebo, 'maps', map_file),
        'map_start_pose': [0.0, 0.0, 0.0],  # x, y, yaw
    }
    
    # SLAM Toolbox node in localization mode
    slam_toolbox_node = Node(
        package='slam_toolbox',
        executable='localization_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[localization_params]
    )
    
    return LaunchDescription([
        declare_use_sim_time,
        declare_map_file,
        slam_toolbox_node,
    ])
