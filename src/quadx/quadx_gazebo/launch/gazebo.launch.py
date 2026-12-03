#!/usr/bin/env python3
"""
ROS 2 Launch file for QuadX robot in Gazebo Fortress (Ignition)
Adapted for ros_gz_sim and gz_ros2_control
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    # Package directories
    pkg_quadx_description = get_package_share_directory('quadx_description')
    pkg_quadx_gazebo = get_package_share_directory('quadx_gazebo')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    # Launch arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    
    declare_use_sim_time = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock'
    )

    # Process xacro file
    xacro_file = os.path.join(pkg_quadx_description, 'xacro', 'robot.xacro')
    robot_description = xacro.process_file(
        xacro_file,
        mappings={'robot_name': 'quadx'}
    ).toxml()

    # World file (SDF format for Ignition/Fortress)
    world_file = os.path.join(pkg_quadx_gazebo, 'world', 'empty.sdf')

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

    # Gazebo Fortress (Ignition) via ros_gz_sim
    # -r flag runs simulation immediately, -v4 is verbose level
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ]),
        launch_arguments={
            'gz_args': ['-r -v4 ', world_file],
            'on_exit_shutdown': 'true'
        }.items()
    )

    # Spawn robot using ros_gz_sim
    # Spawn at straight-leg height (0.43m) so feet touch ground with joints=0
    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_entity',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'quadx',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.43',
        ]
    )

    # ros_gz_bridge for clock topic (essential for use_sim_time)
    ros_gz_bridge_clock = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge_clock',
        output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
        ]
    )

    # ros_gz_bridge for IMU sensor
    ros_gz_bridge_imu = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge_imu',
        output='screen',
        arguments=[
            '/imu/data@sensor_msgs/msg/Imu@gz.msgs.IMU'
        ]
    )

    # ros_gz_bridge for Lidar sensor
    ros_gz_bridge_lidar = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge_lidar',
        output='screen',
        arguments=[
            '/scan@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan'
        ]
    )

    # ros_gz_bridge for Camera sensor
    ros_gz_bridge_camera = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge_camera',
        output='screen',
        arguments=[
            '/color/image_raw@sensor_msgs/msg/Image@gz.msgs.Image'
        ]
    )

    # Joint State Broadcaster Spawner
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager-timeout', '60'],
        output='screen',
    )

    # Joint Group Controller Spawner
    joint_group_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_group_controller', '--controller-manager-timeout', '60'],
        output='screen',
    )

    # Delay joint_group_controller until joint_state_broadcaster is ready
    delay_joint_group_controller = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[joint_group_controller_spawner],
        )
    )

    # Quadruped Controller Node
    quadruped_controller = Node(
        package='quadx_controller',
        executable='robot_controller_gazebo.py',
        name='quadruped_controller',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'verbose': False,
        }]
    )

    # Delay controller start until joint_group_controller is ready
    delay_quadruped_controller = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_group_controller_spawner,
            on_exit=[quadruped_controller],
        )
    )

    # Cmd Vel Publisher Node
    cmd_vel_pub = Node(
        package='quadx_controller',
        executable='cmd_vel_pub.py',
        name='cmd_vel_pub',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
        }]
    )

    # Odometry Node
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

    return LaunchDescription([
        declare_use_sim_time,
        robot_state_publisher,
        gazebo,
        spawn_entity,
        ros_gz_bridge_clock,
        ros_gz_bridge_imu,
        ros_gz_bridge_lidar,
        ros_gz_bridge_camera,
        joint_state_broadcaster_spawner,
        delay_joint_group_controller,
        delay_quadruped_controller,
        cmd_vel_pub,
        odom_node,
    ])

