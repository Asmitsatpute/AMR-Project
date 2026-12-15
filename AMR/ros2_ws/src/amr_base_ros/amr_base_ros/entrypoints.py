"""Run installed copies of canonical tools without duplicating their behavior."""
from pathlib import Path
import runpy
import sys

from ament_index_python.packages import get_package_share_directory


def _run(name):
    tools = Path(get_package_share_directory('amr_base_ros')) / 'tools'
    original_path = sys.path[:]
    try:
        # Existing tools intentionally use sibling imports such as protocol.
        sys.path.insert(0, str(tools))
        runpy.run_path(str(tools / (name + '.py')), run_name='__main__')
    finally:
        sys.path[:] = original_path


def teleop_bridge():
    _run('teleop_bridge')


def teleop_keyboard():
    _run('teleop_keyboard')


def teleop_keyboard_sticky():
    tools = Path(get_package_share_directory('amr_base_ros')) / 'tools'
    original_path = sys.path[:]
    try:
        sys.path.insert(0, str(tools))
        module = runpy.run_path(str(tools / 'teleop_keyboard.py'), run_name='amr_sticky_keyboard')
        module['sticky_main']()
    finally:
        sys.path[:] = original_path


def watch_data():
    _run('watch_data')


def base_check():
    _run('base_check')


def imu_stationary_check():
    _run('imu_stationary_check')
