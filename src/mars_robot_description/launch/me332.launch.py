"""Select the official ME332 maze with or without the bonus terrain."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def bringup(context):
    profile = LaunchConfiguration('profile').perform(context)
    localization = LaunchConfiguration('localization').perform(context)
    gazebo = Path(get_package_share_directory('quadx_gazebo'))
    description = Path(get_package_share_directory('mars_robot_description'))
    stem = 'me332_basic' if profile == 'basic' else 'me332_course'
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(description / 'launch/mars_gazebo.launch.py')),
        launch_arguments={
            'world': str(gazebo / 'world' / f'{stem}.sdf'),
            'map': str(gazebo / 'maps' / f'{stem}.yaml'),
            'gui': LaunchConfiguration('gui'),
            'rviz': 'false',
            'navigation': 'true',
            'trot_stride_scale': '1.22',
            'spawn_yaw': '-1.5707963',
            'goal_tolerance': '0.13',
            'use_amcl': str(localization == 'amcl').lower(),
            'me332_amcl_tuning': str(profile == 'basic' and localization == 'amcl').lower(),
            'ground_truth_localization': str(localization == 'gazebo').lower(),
            'stair_me332': str(profile == 'bonus').lower(),
            'stair_support_recovery': LaunchConfiguration('stair_support_recovery'),
            'stair_contact_planner': LaunchConfiguration('stair_contact_planner'),
        }.items(),
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value='basic', choices=['basic', 'bonus']),
        DeclareLaunchArgument('localization', default_value='gazebo', choices=['gazebo', 'amcl']),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('stair_support_recovery', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('stair_contact_planner', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=bringup),
    ])
