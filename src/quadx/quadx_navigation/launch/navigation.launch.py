#!/usr/bin/env python3
"""
Navigation Launch File for Testbed Navigation

This launch file brings up the full navigation stack including:
- Map server
- AMCL localization
- Planner server (NavfnPlanner)
- Controller server (DWB)
- Behavior tree navigator
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    # Get package directories
    quadx_gazebo_dir = get_package_share_directory('quadx_gazebo')
    quadx_navigation_dir = get_package_share_directory('quadx_navigation')

    # Configuration files
    amcl_params_file = os.path.join(quadx_navigation_dir, 'config', 'amcl_params.yaml')
    nav2_params_file = os.path.join(quadx_navigation_dir, 'config', 'nav2_params.yaml')
    tune = LaunchConfiguration('me332_amcl_tuning')

    def profile_value(official, default):
        return PythonExpression([repr(official), " if '", tune, "' == 'true' else ", repr(default)])

    # The official walls are already rasterized. Retain laser collision
    # avoidance locally, while preventing AMCL drift from painting duplicate
    # walls across the only global passage.
    nav2_params_file = RewrittenYaml(
        source_file=nav2_params_file,
        param_rewrites={
            'global_costmap.global_costmap.ros__parameters.obstacle_layer.enabled':
                profile_value('false', 'true'),
            'local_costmap.local_costmap.ros__parameters.inflation_layer.inflation_radius':
                profile_value('0.22', '0.25'),
        }, convert_types=True)
    amcl_params_file = RewrittenYaml(
        source_file=amcl_params_file,
        param_rewrites={
            'amcl.ros__parameters.min_particles': profile_value('900', '500'),
            'amcl.ros__parameters.max_particles': profile_value('3000', '2000'),
            'amcl.ros__parameters.update_min_a': profile_value('0.10', '0.2'),
            'amcl.ros__parameters.update_min_d': profile_value('0.10', '0.25'),
            'amcl.ros__parameters.laser_min_range': profile_value('0.25', '0.1'),
            'amcl.ros__parameters.laser_model_type':
                profile_value('likelihood_field_prob', 'likelihood_field'),
        }, convert_types=True)

    # Launch arguments
    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml_file = LaunchConfiguration('map')
    rviz = LaunchConfiguration('rviz')
    initial_x = ParameterValue(LaunchConfiguration('initial_x'), value_type=float)
    initial_y = ParameterValue(LaunchConfiguration('initial_y'), value_type=float)
    initial_yaw = ParameterValue(LaunchConfiguration('initial_yaw'), value_type=float)
    use_amcl = LaunchConfiguration('use_amcl')
    goal_tolerance = ParameterValue(LaunchConfiguration('goal_tolerance'), value_type=float)

    # Declare launch arguments
    declare_use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )

    declare_map_yaml_arg = DeclareLaunchArgument(
        'map',
        default_value=os.path.join(quadx_gazebo_dir, 'maps', 'map.yaml'),
        description='Full path to map yaml file to load'
    )
    declare_rviz_arg = DeclareLaunchArgument('rviz', default_value='true')
    declare_initial_x_arg = DeclareLaunchArgument('initial_x', default_value='0.0')
    declare_initial_y_arg = DeclareLaunchArgument('initial_y', default_value='0.0')
    declare_initial_yaw_arg = DeclareLaunchArgument('initial_yaw', default_value='0.0')
    declare_use_amcl_arg = DeclareLaunchArgument('use_amcl', default_value='true')
    declare_goal_tolerance_arg = DeclareLaunchArgument('goal_tolerance', default_value='0.25')

    # Map server node
    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'yaml_filename': map_yaml_file
        }]
    )

    # AMCL node for localization
    amcl_node = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[
            amcl_params_file,
            {'use_sim_time': use_sim_time,
             'initial_pose.x': initial_x,
             'initial_pose.y': initial_y,
             'initial_pose.yaw': initial_yaw}
        ],
        condition=IfCondition(use_amcl),
    )

    # Controller server (DWB local planner)
    controller_server_node = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[
            nav2_params_file,
            {'use_sim_time': use_sim_time,
             'goal_checker.xy_goal_tolerance': goal_tolerance,
             'goal_checker.yaw_goal_tolerance': goal_tolerance,
             'FollowPath.xy_goal_tolerance': goal_tolerance,
             'FollowPath.trans_stopped_velocity': 0.02}
        ]
    )

    # Planner server (NavfnPlanner global planner)
    planner_server_node = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[
            nav2_params_file,
            {'use_sim_time': use_sim_time}
        ]
    )

    # Behavior tree navigator
    bt_navigator_node = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[
            nav2_params_file,
            {'use_sim_time': use_sim_time}
        ]
    )

    # Behavior server for recovery behaviors (spin, backup, wait)
    behavior_server_node = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=[
            nav2_params_file,
            {'use_sim_time': use_sim_time}
        ]
    )

    # Lifecycle manager to activate all navigation nodes
    lifecycle_manager_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': True,
            'node_names': [
                'map_server',
                'amcl',
                'controller_server',
                'planner_server',
                'behavior_server',
                'bt_navigator'
            ]
        }],
        condition=IfCondition(use_amcl),
    )
    lifecycle_manager_without_amcl = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': True,
            'node_names': ['map_server', 'controller_server', 'planner_server',
                           'behavior_server', 'bt_navigator'],
        }],
        condition=UnlessCondition(use_amcl),
    )

    # RViz config file
    rviz_config_file = os.path.join(quadx_navigation_dir, 'rviz', 'navigation.rviz')

    # RViz node
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz),
    )

    return LaunchDescription([
        declare_use_sim_time_arg,
        declare_map_yaml_arg,
        declare_rviz_arg,
        declare_initial_x_arg,
        declare_initial_y_arg,
        declare_initial_yaw_arg,
        DeclareLaunchArgument('me332_amcl_tuning', default_value='false'),
        declare_use_amcl_arg,
        declare_goal_tolerance_arg,
        map_server_node,
        amcl_node,
        controller_server_node,
        planner_server_node,
        behavior_server_node,
        bt_navigator_node,
        lifecycle_manager_node,
        lifecycle_manager_without_amcl,
        rviz_node
    ])
