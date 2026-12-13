import atexit
import fcntl
import os
from pathlib import Path
from tempfile import gettempdir
from uuid import uuid4
from xml.etree import ElementTree

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction,
    RegisterEventHandler, TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def start_on_success(process, actions, *, failure, shutdown=False):
    def on_exit(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            message = f'{failure} ({event.process_name}, exit {event.returncode})'
            get_logger('mars_gazebo').error(message)
            return [EmitEvent(event=Shutdown(reason=message))] if shutdown else []
        return actions

    return RegisterEventHandler(OnProcessExit(target_action=process, on_exit=on_exit))


def reserve_ros_domain(context):
    domain = int(context.environment.get('ROS_DOMAIN_ID') or '0')
    directory = Path(gettempdir()) / f'mars-escape-{os.getuid()}'
    directory.mkdir(mode=0o700, exist_ok=True)
    lock = (directory / f'ros-domain-{domain}.lock').open('a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        lock.close()
        message = (
            f'Mars simulation already owns ROS_DOMAIN_ID={domain}. '
            'Use its existing window, stop its launch, or select a different ROS domain.'
        )
        get_logger('mars_gazebo').error(message)
        return [EmitEvent(event=Shutdown(reason=message))]
    # Keep the lock until this launch process has finished stopping its children.
    atexit.register(lock.close)
    return simulation_actions(context)


def simulation_actions(context):
    mars = Path(get_package_share_directory('mars_robot_description'))
    description = xacro.process_file(
        str(mars / 'urdf' / 'mars_robot.urdf.xacro'),
        mappings={'robot_name': 'go2', 'enable_arm_control': 'true', 'guard_arm_commands': 'true',
                  'target_camera_y': '-0.40' if LaunchConfiguration('stair_me332').perform(context) == 'true' else '0.40'},
    ).toxml()
    with (mars / 'config' / 'mars_robot_control.yaml').open() as config:
        control = yaml.safe_load(config)['/**']
    controller_joints = control['arm_controller']['ros__parameters']['joints']
    controller_types = control['controller_manager']['ros__parameters']
    controller_names = ('joint_state_broadcaster', 'joint_group_controller', 'arm_controller')
    partition = {'GZ_PARTITION': f'mars_escape_{uuid4().hex}'}
    model = ElementTree.fromstring(description)
    joint_tags = [model.find(f"./joint[@name='{name}']") for name in controller_joints]
    arm_joints = [joint.get('name') for joint in joint_tags if joint.find('mimic') is None]
    arm_limits = [joint.find('limit') for joint in joint_tags if joint.find('mimic') is None]
    primary = arm_joints.index('finger_joint_1')
    command_indices = []
    follower_limits = []
    for joint in joint_tags:
        mimic = joint.find('mimic')
        if mimic is None:
            command_indices.append(arm_joints.index(joint.get('name')))
            continue
        if (mimic.get('joint') != arm_joints[primary]
                or float(mimic.get('multiplier', '1')) != 1
                or float(mimic.get('offset', '0')) != 0):
            raise ValueError(f'{joint.get("name")} must follow finger_joint_1 at 1:1')
        command_indices.append(primary)
        follower_limits.append(joint.find('limit'))

    lower = [float(limit.attrib['lower']) for limit in arm_limits]
    upper = [float(limit.attrib['upper']) for limit in arm_limits]
    # Keep the simulated velocity servos away from the exact mechanical open stop.
    lower[primary] = max(0.005, lower[primary], *(float(limit.get('lower')) for limit in follower_limits))
    upper[primary] = min(upper[primary], *(float(limit.get('upper')) for limit in follower_limits))
    if lower[primary] >= upper[primary]:
        raise ValueError('The three fingers have no common command range')

    sim_time = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    arm_guard = Node(
        package='mars_robot_description', executable='arm_command_guard.py',
        parameters=[sim_time, {
            'lower_limits': lower,
            'upper_limits': upper,
            'command_indices': command_indices,
        }], output='screen',
    )
    server = ExecuteProcess(
        cmd=['gz', 'sim', '--force-version', '8', '-s', '-r', '--headless-rendering',
             '-v', '3', LaunchConfiguration('world')],
        name='gazebo_server', output='screen', additional_env=partition,
        on_exit=EmitEvent(event=Shutdown(reason='Gazebo server exited')),
    )
    gui = ExecuteProcess(
        cmd=['gz', 'sim', '--force-version', '8', '-g'],
        name='gazebo_gui', output='screen',
        condition=IfCondition(LaunchConfiguration('gui')),
        additional_env={**partition, 'QT_QPA_PLATFORMTHEME': 'generic'},
    )
    state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[sim_time, {'robot_description': description}], output='screen',
    )
    spawn = Node(
        package='ros_gz_sim', executable='create', name='spawn_mars_escape',
        arguments=['-world', 'default', '-topic', 'robot_description', '-name', 'mars_escape',
                   '-x', LaunchConfiguration('spawn_x'),
                   '-y', LaunchConfiguration('spawn_y'),
                   '-z', LaunchConfiguration('spawn_z'),
                   '-Y', LaunchConfiguration('spawn_yaw')],
        output='screen', additional_env=partition,
    )
    graph_check = Node(
        package='mars_robot_description', executable='start_controllers.py',
        arguments=['--check-graph'], output='screen',
    )
    controllers = Node(
        package='mars_robot_description', executable='start_controllers.py',
        arguments=[f'{name}={controller_types[name]["type"]}' for name in controller_names],
        output='screen',
    )
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        parameters=[{'config_file': str(mars / 'config' / 'gz_bridge.yaml')}],
        output='screen', additional_env=partition,
    )
    contacts = Node(
        package='mars_robot_description', executable='foot_contacts.py',
        parameters=[sim_time], output='screen',
    )
    go2 = Node(
        package='quadx_controller', executable='robot_controller_gazebo.py',
        parameters=[sim_time, {
            'startup_delay': 0.0,
            'cmd_vel_default_gait': ParameterValue(LaunchConfiguration('cmd_vel_default_gait'), value_type=bool),
            'trot_step_height': ParameterValue(LaunchConfiguration('trot_step_height'), value_type=float),
            'trot_stride_scale': ParameterValue(LaunchConfiguration('trot_stride_scale'), value_type=float),
            'stair_single_leg': ParameterValue(LaunchConfiguration('stair_single_leg'), value_type=bool),
            'stair_terrain_feedback': ParameterValue(LaunchConfiguration('stair_terrain_feedback'), value_type=bool),
            'stair_static_gait': ParameterValue(LaunchConfiguration('stair_static_gait'), value_type=bool),
            'stair_me332': ParameterValue(LaunchConfiguration('stair_me332'), value_type=bool),
            'stair_support_recovery': ParameterValue(
                LaunchConfiguration('stair_support_recovery'), value_type=bool),
            'stair_contact_planner': ParameterValue(LaunchConfiguration('stair_contact_planner'), value_type=bool),
            'stair_start_x': ParameterValue(LaunchConfiguration('spawn_x'), value_type=float),
            'stair_start_y': ParameterValue(LaunchConfiguration('spawn_y'), value_type=float),
        }],
        remappings=[('foot_contact', 'planned_foot_contact'),
                    ('stair_measured_contacts', 'foot_contact')], output='screen',
    )
    velocity = Node(
        package='quadx_controller', executable='cmd_vel_pub.py',
        parameters=[sim_time, {'cmd_vel_timeout': 0.5}], output='screen',
    )
    odometry = Node(
        package='quadx_controller', executable='QuadrupedOdometryNode.py',
        parameters=[sim_time, {'base_frame_id': 'base_link', 'use_measured_joints': True,
                               'planned_support_fallback': ParameterValue(
                                   LaunchConfiguration('me332_amcl_tuning'), value_type=bool)}],
        output='screen',
    )
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(Path(get_package_share_directory('quadx_navigation')) / 'launch' / 'navigation.launch.py')
        ),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'rviz': LaunchConfiguration('rviz'),
            'initial_x': LaunchConfiguration('spawn_x'),
            'initial_y': LaunchConfiguration('spawn_y'),
            'initial_yaw': LaunchConfiguration('spawn_yaw'),
            'me332_amcl_tuning': LaunchConfiguration('me332_amcl_tuning'),
            'use_amcl': LaunchConfiguration('use_amcl'),
            'goal_tolerance': LaunchConfiguration('goal_tolerance'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('navigation')),
    )
    sim_localization = Node(
        package='mars_robot_description', executable='sim_localization.py',
        parameters=[sim_time], output='screen', additional_env=partition,
        condition=IfCondition(LaunchConfiguration('ground_truth_localization')),
    )
    return [
        start_on_success(
            graph_check, [
                LogInfo(msg=f'Gazebo Transport partition: {partition["GZ_PARTITION"]}'),
                server, state_publisher, bridge, contacts, spawn,
            ],
            failure='ROS graph check failed; Gazebo was not started', shutdown=True,
        ),
        start_on_success(
            spawn, [gui, controllers],
            failure='Robot creation failed; see the ros_gz_sim create diagnostic',
        ),
        start_on_success(
            controllers, [go2, velocity, odometry, arm_guard, sim_localization,
                          TimerAction(period=8.0, actions=[navigation])],
            failure='Controller setup failed; Gazebo and the GUI remain available for inspection',
        ),
        graph_check,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false', description='Open a separate Gazebo GUI'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('spawn_x', default_value='0.0'),
        DeclareLaunchArgument('spawn_y', default_value='0.0'),
        DeclareLaunchArgument('spawn_z', default_value='0.29'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
        DeclareLaunchArgument('trot_step_height', default_value='0.06'),
        DeclareLaunchArgument('trot_stride_scale', default_value='1.0'),
        DeclareLaunchArgument('stair_single_leg', default_value='false'),
        DeclareLaunchArgument('stair_terrain_feedback', default_value='false'),
        DeclareLaunchArgument('stair_static_gait', default_value='false'),
        DeclareLaunchArgument('stair_me332', default_value='false'),
        DeclareLaunchArgument('stair_support_recovery', default_value='false'),
        DeclareLaunchArgument('stair_contact_planner', default_value='false'),
        DeclareLaunchArgument('cmd_vel_default_gait', default_value='true'),
        DeclareLaunchArgument('navigation', default_value='false'),
        DeclareLaunchArgument('use_amcl', default_value='true'),
        DeclareLaunchArgument('ground_truth_localization', default_value='false'),
        DeclareLaunchArgument('me332_amcl_tuning', default_value='false'),
        DeclareLaunchArgument('goal_tolerance', default_value='0.25'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument(
            'map',
            default_value=str(Path(get_package_share_directory('quadx_gazebo')) / 'maps' / 'map.yaml'),
        ),
        DeclareLaunchArgument(
            'world',
            default_value=str(Path(get_package_share_directory('quadx_gazebo')) / 'world' / 'empty.sdf'),
            description='Gazebo SDF world. The world name must be default.',
        ),
        OpaqueFunction(function=reserve_ros_domain),
    ])
