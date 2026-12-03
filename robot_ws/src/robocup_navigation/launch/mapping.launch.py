"""Competition SLAM with rotation-aware scan sampling; raw /scan is preserved."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,EmitEvent,RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    own=get_package_share_directory('robocup_navigation')
    clock={'use_sim_time':ParameterValue(LaunchConfiguration('use_sim_time'),value_type=bool)}
    gate=Node(package='robocup_navigation',executable='mapping_scan_gate',
        name='robocup_mapping_scan_gate',output='screen',parameters=[clock])
    slam=Node(package='slam_toolbox',executable='async_slam_toolbox_node',
        name='slam_toolbox',output='screen',parameters=[LaunchConfiguration('params'),
        clock, {'transform_publish_period':0.0}],
        remappings=[('odom','odom_combined')])
    return LaunchDescription([
        DeclareLaunchArgument('params',default_value=os.path.join(own,'config','mapping_competition.yaml')),
        DeclareLaunchArgument('use_sim_time',default_value='false'),
        RegisterEventHandler(OnProcessExit(target_action=gate,on_exit=[EmitEvent(event=Shutdown(reason='Mapping scan gate exited'))])),
        RegisterEventHandler(OnProcessExit(target_action=slam,on_exit=[EmitEvent(event=Shutdown(reason='SLAM exited'))])),
        gate,slam])
