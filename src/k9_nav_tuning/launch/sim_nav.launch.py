"""Launch the K9 simulation and Nav2 together for manual or scripted tuning.

The simulation begins first; Nav2 starts after a short delay so clock, robot
description and controllers exist before costmaps are configured. Load an
optional parameter overlay with e.g.:

  ros2 launch k9_nav_tuning sim_nav.launch.py \
      use_sim_time:=true overlay:=/tmp/tuning.yaml

All default arguments preserve the existing simulation and navigation
configuration.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bringup = Path(get_package_share_directory('k9_robot_bringup'))
    nav = Path(get_package_share_directory('k9_ros2_nav'))

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(bringup / 'launch' / 'k9_robot_gazebo.launch.py')
        ),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'gui': LaunchConfiguration('gui'),
            'rviz': LaunchConfiguration('rviz'),
        }.items(),
    )

    nav_launch = TimerAction(
        period=LaunchConfiguration('nav_delay'),
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(nav / 'launch' / 'navigation.launch.py')
                ),
                launch_arguments={
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                    'params_file': LaunchConfiguration('overlay'),
                }.items(),
            ),
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value=str(bringup / 'worlds' / 'empty_world.sdf'),
            description='SDF world path (or world name in k9_robot_bringup).',
        ),
        DeclareLaunchArgument(
            'overlay',
            default_value='',
            description='Optional Nav2 YAML overlay merged over k9_ros2_nav config.',
        ),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument(
            'nav_delay',
            default_value='8.0',
            description='Seconds between starting Gazebo and starting Nav2.',
        ),
        sim,
        nav_launch,
    ])
