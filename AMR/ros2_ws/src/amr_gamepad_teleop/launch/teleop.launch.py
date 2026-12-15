"""Explicit operator launch only; never starts an Agent or clears/calibrates."""
from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _start(context):
    if LaunchConfiguration('mapping_verified').perform(context).lower() != 'true':
        raise RuntimeError('Blocked: run inspect.launch.py and verify mapping first; '
                           'explicit mapping_verified:=true is required')
    config = Path(get_package_share_directory('amr_gamepad_teleop')) / 'config/redgear_xinput.yaml'
    log = Path.home() / 'AMR/results' / ('gamepad-bridge-' + time.strftime('%Y%m%d-%H%M%S') + '.json')
    mapper = Node(package='amr_gamepad_teleop', executable='gamepad', output='screen',
                  parameters=[str(config), {'enable_commands': True, 'mapping_verified': True}])
    bridge = Node(
        package='amr_base_ros', executable='teleop_bridge', output='screen',
        arguments=['--cmd-topic', '/amr/gamepad/cmd_vel', '--log', str(log)],
        remappings=[
            ('/amr/teleop/arm', '/amr/gamepad/arm'),
            ('/amr/teleop/stop', '/amr/gamepad/stop'),
            ('/amr/teleop/status', '/amr/gamepad/bridge_status'),
        ])
    return [
        RegisterEventHandler(OnProcessExit(
            target_action=mapper, on_exit=[EmitEvent(event=Shutdown(reason='Gamepad node exited'))])),
        RegisterEventHandler(OnProcessExit(
            target_action=bridge, on_exit=[EmitEvent(event=Shutdown(reason='Teleop bridge exited'))])),
        mapper,
        TimerAction(period=1.0, actions=[bridge]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mapping_verified', default_value='false',
                              description='Explicit operator confirmation after read-only mapping checks'),
        OpaqueFunction(function=_start),
    ])
