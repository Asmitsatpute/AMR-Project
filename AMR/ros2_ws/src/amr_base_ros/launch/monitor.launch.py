"""Start one read-only monitor. No Agent, bridge, arming or motor commands."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('data', default_value='encoders',
                              choices=['encoders', 'imu']),
        Node(package='amr_base_ros', executable='watch_data',
             arguments=[LaunchConfiguration('data')], output='screen'),
    ])
