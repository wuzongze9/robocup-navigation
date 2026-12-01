"""Shared base/sensors, once; the driver accepts only the guarded velocity."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, GroupAction,
                            IncludeLaunchDescription, LogInfo, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue


def _stop_base_on_process_exit(event, context):
    """Every process in this shared-base profile is required to stay alive.

    A launch-scoped handler also sees the driver's Node inside the vendor
    IncludeLaunchDescription. A dead guard must not leave that driver running.
    This requests orderly process shutdown; it is not a hardware stop proof.
    """
    if context.is_shutdown:
        return []
    name = getattr(event, 'process_name', 'shared-base child')
    code = getattr(event, 'returncode', 'unknown')
    reason = 'Required base process exited: %s (code %s)' % (name, code)
    return [LogInfo(msg=reason), EmitEvent(event=Shutdown(reason=reason))]


def generate_launch_description():
    vendor = get_package_share_directory('turn_on_wheeltec_robot')
    arguments = [DeclareLaunchArgument(name, default_value=value) for name, value in (
        ('max_linear_x', '0.15'), ('max_linear_y', '0.10'), ('max_angular_z', '0.40'),
        ('manual_max_linear_x', '0.40'), ('manual_max_linear_y', '0.10'), ('manual_max_angular_z', '0.80'))]
    shared_base = GroupAction(actions=[
        SetRemap(src='cmd_vel', dst='/robocup/base_cmd_vel'),
        # This competition profile does not enable the driver's separate
        # automatic-docking serial command paths. Keep legacy callers isolated.
        SetRemap(src='red_vel', dst='/robocup/disabled_red_vel'),
        SetRemap(src='robot_recharge_flag', dst='/robocup/disabled_robot_recharge_flag'),
        SetRemap(src='/set_charge', dst='/robocup/disabled_set_charge'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(vendor, 'launch', 'turn_on_wheeltec_robot.launch.py'))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(vendor, 'launch', 'wheeltec_lidar.launch.py'))),
    ])
    guard = Node(
        package='robocup_navigation', executable='velocity_guard',
        name='robocup_velocity_guard', output='screen',
        parameters=[{name: ParameterValue(LaunchConfiguration(name), value_type=float)
                     for name in ('max_linear_x', 'max_linear_y', 'max_angular_z',
                                  'manual_max_linear_x', 'manual_max_linear_y', 'manual_max_angular_z')}],
    )
    # Register before starting children, including the guard, so startup exits
    # are also caught. Vendor base/lidar children are all persistent in the
    # inspected backup. This handler is scoped to this base launch process;
    # mapping/navigation are separate launch processes owned by the console.
    critical_exit = RegisterEventHandler(OnProcessExit(on_exit=_stop_base_on_process_exit))
    return LaunchDescription(arguments + [critical_exit, guard, shared_base])
