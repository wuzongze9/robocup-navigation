"""SLAM only. Start the shared base separately; do not start AMCL with this."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    vendor = get_package_share_directory('wheeltec_slam_toolbox')
    default_params = os.path.join(vendor, 'config', 'mapper_params_online_async.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=default_params),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node',
             name='slam_toolbox', output='screen',
             parameters=[LaunchConfiguration('params'),
                         {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                                         value_type=bool)}],
             remappings=[('odom', 'odom_combined')]),
    ])
