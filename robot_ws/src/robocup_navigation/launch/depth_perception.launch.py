"""Depth-only Gemini plus bounded processing; no base or velocity publisher."""
import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription,DeclareLaunchArgument,OpaqueFunction,RegisterEventHandler,EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def _depth_node(context):
    from robocup_navigation.depth_filter import approved_depth_config
    config=LaunchConfiguration('depth_config').perform(context)
    return [Node(package='robocup_navigation',executable='depth_obstacle_filter',name='robocup_depth_filter',output='screen',parameters=[config,{'calibration_verified':approved_depth_config(config)}])]

def generate_launch_description():
    own=get_package_share_directory('robocup_navigation')
    camera=os.path.join(get_package_share_directory('astra_camera'),'launch','gemini.launch.xml')
    return LaunchDescription([
        DeclareLaunchArgument('search_rgb',default_value='false'),
        DeclareLaunchArgument('depth_config',default_value=os.path.join(own,'config','depth_filter.yaml')),
        RegisterEventHandler(OnProcessExit(on_exit=[EmitEvent(
            event=Shutdown(reason="Depth camera or filter exited"))])),
        IncludeLaunchDescription(AnyLaunchDescriptionSource(camera),launch_arguments={'enable_color':LaunchConfiguration('search_rgb'),'use_uvc_camera':LaunchConfiguration('search_rgb'),'enable_ir':'false','enable_depth':'true','enable_point_cloud':'false','enable_colored_point_cloud':'false'}.items()),
        OpaqueFunction(function=_depth_node),
    ])
