"""Read-only gamepad inspection. No bridge or robot command publishers."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = Path(get_package_share_directory('amr_gamepad_teleop')) / 'config/redgear_xinput.yaml'
    return LaunchDescription([
        DeclareLaunchArgument('duration', default_value='0.0',
                              description='Monitor duration in seconds; zero runs until Ctrl+C'),
        Node(package='amr_gamepad_teleop', executable='gamepad', output='screen',
             parameters=[str(config), {
                 'enable_commands': False,
                 'monitor_seconds': ParameterValue(LaunchConfiguration('duration'), value_type=float),
             }]),
    ])
