"""Fixed-map AMCL/Nav2 only: no base, SLAM mapper, or waypoint_cycle."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap


def generate_launch_description():
    vendor = get_package_share_directory('wheeltec_nav2')
    own = get_package_share_directory('robocup_navigation')
    default_params = os.path.join(own, 'config', 'nav2_competition.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('map', description='Absolute path to the selected map YAML'),
        DeclareLaunchArgument('params', default_value=default_params),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        GroupAction(actions=[
            SetRemap(src='cmd_vel', dst='/robocup/nav_cmd_vel'),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(
                os.path.join(vendor, 'launch', 'bringup_launch.py')),
                launch_arguments={
                    'map': LaunchConfiguration('map'),
                    'params_file': LaunchConfiguration('params'),
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                    'slam': 'False',
                    # Separate nodes honor the inherited velocity remapping.
                    'use_composition': 'False',
                    'autostart': 'True',
                }.items()),
        ]),
    ])
