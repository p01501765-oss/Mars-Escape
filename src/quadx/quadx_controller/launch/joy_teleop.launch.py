#!/usr/bin/python3
"""
Joy Teleop Launch File for quadx robot.

This provides an optional joystick interface for controlling the robot
using the left analog stick for velocity commands.

Usage:
    ros2 launch quadx_controller joy_teleop.launch.py

Requirements:
    sudo apt install ros-humble-joy ros-humble-teleop-twist-joy
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Launch arguments
    use_sim_time = LaunchConfiguration('use_sim_time')
    joy_dev = LaunchConfiguration('joy_dev')
    
    declare_use_sim_time = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='true',
        description='Use simulation clock'
    )
    
    declare_joy_dev = DeclareLaunchArgument(
        name='joy_dev',
        default_value='/dev/input/js0',
        description='Joystick device path'
    )
    
    # Joy node - reads joystick input
    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        parameters=[{
            'use_sim_time': use_sim_time,
            'dev': joy_dev,
            'deadzone': 0.1,
            'autorepeat_rate': 20.0,
        }]
    )
    
    # Teleop twist joy - converts joystick to cmd_vel
    # Configuration for standard gamepad (Xbox/PS4/Logitech):
    # - Left stick Y-axis (axis 1): linear.x (forward/backward)
    # - Left stick X-axis (axis 0): angular.z (turn left/right)
    # - Button 1 (B/Circle): Cycle modes (REST → TROT → CRAWL → STAND)
    # - Enable button: L1/LB (button 4)
    # - Turbo button: R1/RB (button 5)
    teleop_twist_joy_node = Node(
        package='teleop_twist_joy',
        executable='teleop_node',
        name='teleop_twist_joy_node',
        parameters=[{
            'use_sim_time': use_sim_time,
            # Axis mappings (left analog stick)
            'axis_linear.x': 1,      # Left stick Y-axis
            'axis_angular.yaw': 0,   # Left stick X-axis
            'axis_angular.pitch': 4, # Right stick Y-axis
            'axis_angular.roll': 3,  # Right stick X-axis
            # Scale factors
            'scale_linear.x': 0.5,   # Max 0.5 m/s forward
            'scale_angular.yaw': 1.0, # Max 1.0 rad/s turn
            'scale_angular.pitch': 0.5, # Max 0.5 rad/s pitch
            'scale_angular.roll': 0.5,  # Max 0.5 rad/s roll
            # Turbo mode (hold R1/RB)
            'scale_linear_turbo.x': 1.0,
            'scale_angular_turbo.yaw': 2.0,
            # Enable buttons
            'enable_button': 4,       # L1/LB to enable
            'enable_turbo_button': 5, # R1/RB for turbo
            # Require enable button to be held
            'require_enable_button': False,
        }],
        remappings=[
            ('cmd_vel', '/cmd_vel'),
        ]
    )
    
    # Joy mode cycler - cycles through robot modes with button press
    joy_mode_cycler_node = Node(
        package='quadx_controller',
        executable='joy_mode_cycler.py',
        name='joy_mode_cycler',
        parameters=[{
            'use_sim_time': use_sim_time,
        }],
        output='screen'
    )
    
    return LaunchDescription([
        declare_use_sim_time,
        declare_joy_dev,
        joy_node,
        teleop_twist_joy_node,
        joy_mode_cycler_node,
    ])
