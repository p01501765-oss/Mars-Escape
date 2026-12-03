#!/usr/bin/python3
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # Get the package directory
    pkg_share = get_package_share_directory('quadx_description')
    
    # Paths
    default_model_path = os.path.join(pkg_share, 'urdf', 'go2_description.urdf')
    
    # Launch arguments
    use_sim_time = LaunchConfiguration('use_sim_time')
    rviz_config_file = LaunchConfiguration('rviz_config_file')
    gui = LaunchConfiguration('gui')
    
    # Declare launch arguments
    declare_use_sim_time = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )
    
    declare_rviz_config_file = DeclareLaunchArgument(
        name='rviz_config_file',
        default_value=os.path.join(pkg_share, 'rviz', 'display.rviz'),
        description='Full path to the RVIZ config file to use'
    )
    
    declare_gui = DeclareLaunchArgument(
        name='gui',
        default_value='false',
        description='Launch joint_state_publisher_gui (only for standalone, not with Gazebo)'
    )
    
    # Read the URDF file
    with open(default_model_path, 'r') as infp:
        robot_desc = infp.read()
    
    # Robot State Publisher node
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_desc,
            'use_sim_time': use_sim_time
        }]
    )
    
    # Joint State Publisher GUI node (for standalone testing)
    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        condition=IfCondition(gui)
    )
    
    # RViz2 node with sensor visualization
    rviz2_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file],
        parameters=[{'use_sim_time': use_sim_time}]
    )
    
    return LaunchDescription([
        declare_use_sim_time,
        declare_rviz_config_file,
        declare_gui,
        robot_state_publisher_node,
        joint_state_publisher_gui_node,
        rviz2_node
    ])
