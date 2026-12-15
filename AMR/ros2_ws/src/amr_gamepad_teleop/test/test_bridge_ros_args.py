"""Parse real ROS launch remapping flags, stopping before any ROS initialization."""
from pathlib import Path
import runpy
import sys
from unittest.mock import patch

from ament_index_python.packages import get_package_share_directory
import pytest
import rclpy


class BeforeRosInit(RuntimeError):
    pass


@pytest.mark.parametrize('ros_args', [[], [
    '--ros-args', '-r', '/amr/teleop/arm:=/amr/gamepad/arm',
    '-r', '/amr/teleop/stop:=/amr/gamepad/stop',
    '-r', '/amr/teleop/status:=/amr/gamepad/bridge_status',
]])
def test_bridge_accepts_launch_remappings_without_losing_ros_arguments(ros_args):
    tools = Path(get_package_share_directory('amr_base_ros')) / 'tools'
    argv = ['teleop_bridge', '--cmd-topic', '/amr/gamepad/cmd_vel'] + ros_args
    original = sys.path[:]
    try:
        sys.path.insert(0, str(tools))
        module = runpy.run_path(str(tools / 'teleop_bridge.py'), run_name='bridge_parse_test')

        def before_init(*args, **kwargs):
            assert sys.argv == argv, 'ROS remapping arguments were discarded before rclpy.init'
            raise BeforeRosInit()

        with patch.object(sys, 'argv', argv), patch.object(rclpy, 'init', side_effect=before_init):
            with pytest.raises(BeforeRosInit):
                module['main']()
    finally:
        sys.path[:] = original
