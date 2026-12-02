#!/usr/bin/env python3
"""
QuadX Robot in Testbed Playground World - Gazebo Fortress

Launches the quadx robot in the testbed playground environment using Gazebo Fortress.
This simply overrides the world file from the standard gazebo.launch.py.

Usage:
    ros2 launch quadx_bringup testbed_world.launch.py
    ros2 launch quadx_bringup testbed_world.launch.py rviz:=false joy:=true
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    # Package directories
    pkg_quadx_description = get_package_share_directory('quadx_description')
    pkg_quadx_gazebo = get_package_share_directory('quadx_gazebo')
    pkg_quadx_controller = get_package_share_directory('quadx_controller')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    # Launch arguments
    use_sim_time = LaunchConfiguration('use_sim_time')
    rviz = LaunchConfiguration('rviz')
    joy = LaunchConfiguration('joy')
    
    declare_use_sim_time = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='true',
        description='Use simulation clock'
    )
    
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

    # Process xacro file
    xacro_file = os.path.join(pkg_quadx_description, 'xacro', 'robot.xacro')
    robot_description = xacro.process_file(
        xacro_file,
        mappings={'robot_name': 'quadx'}
    ).toxml()

    # Testbed playground world file
    world_file = os.path.join(pkg_quadx_gazebo, 'world', 'testbed_playground.sdf')

    # Robot State Publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time,
        }]
    )

    # Gazebo Fortress with testbed world
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ]),
        launch_arguments={
            'gz_args': ['-r -v4 ', world_file],
            'on_exit_shutdown': 'true'
        }.items()
    )

    # Spawn quadx robot at testbed spawn position
    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_entity',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'quadx',
            '-x', '0.0',
            '-y', '5.0',
            '-z', '0.43',
        ]
    )

    # ros_gz_bridge nodes (clock, IMU, Lidar, Camera)
    ros_gz_bridge_clock = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge_clock',
        output='screen',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']
    )

    ros_gz_bridge_imu = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge_imu',
        output='screen',
        arguments=['/imu/data@sensor_msgs/msg/Imu@gz.msgs.IMU']
    )

    ros_gz_bridge_lidar = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge_lidar',
        output='screen',
        arguments=['/scan@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan']
    )

    ros_gz_bridge_camera = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge_camera',
        output='screen',
        arguments=['/color/image_raw@sensor_msgs/msg/Image@gz.msgs.Image']
    )

    # Controller spawners
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager-timeout', '60'],
        output='screen',
    )

    joint_group_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_group_controller', '--controller-manager-timeout', '60'],
        output='screen',
    )

    # Quadruped controller and related nodes
    quadruped_controller = Node(
        package='quadx_controller',
        executable='robot_controller_gazebo.py',
        name='quadruped_controller',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time, 'verbose': False}]
    )

    cmd_vel_pub = Node(
        package='quadx_controller',
        executable='cmd_vel_pub.py',
        name='cmd_vel_pub',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    odom_node = Node(
        package='quadx_controller',
        executable='QuadrupedOdometryNode.py',
        name='odom',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'verbose': False,
            'publish_rate': 50,
            'open_loop': False,
            'has_imu_heading': True,
            'is_gazebo': True,
            'imu_topic': '/imu/data',
            'base_frame_id': 'base_link',
            'odom_frame_id': 'odom',
            'enable_odom_tf': True,
        }]
    )

    # RViz (conditional)
    rviz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(pkg_quadx_description, 'launch', 'display.launch.py')
        ]),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(rviz)
    )

    # Joy teleop (conditional)
    joy_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(pkg_quadx_controller, 'launch', 'joy_teleop.launch.py')
        ]),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(joy)
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_rviz,
        declare_joy,
        robot_state_publisher,
        gazebo,
        spawn_entity,
        ros_gz_bridge_clock,
        ros_gz_bridge_imu,
        ros_gz_bridge_lidar,
        ros_gz_bridge_camera,
        joint_state_broadcaster_spawner,
        joint_group_controller_spawner,
        quadruped_controller,
        cmd_vel_pub,
        odom_node,
        rviz_launch,
        joy_launch,
    ])
