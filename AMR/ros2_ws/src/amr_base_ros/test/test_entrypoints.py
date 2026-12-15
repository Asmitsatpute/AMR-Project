"""Offline adapter tests. No ROS nodes, serial ports or command publishers."""
from pathlib import Path
import sys
from unittest.mock import patch

import pytest
from amr_base_ros import entrypoints


@pytest.mark.parametrize('name', [
    'teleop_bridge', 'teleop_keyboard', 'watch_data',
    'base_check', 'imu_stationary_check',
])
def test_entrypoint_runs_canonical_tool(name):
    original = sys.path[:]
    observed = []

    def fake_run(path, run_name):
        observed.append((path, run_name, sys.path[0]))

    with patch.object(entrypoints, 'get_package_share_directory',
                      return_value='/example/share/amr_base_ros'), \
         patch.object(entrypoints.runpy, 'run_path', side_effect=fake_run):
        getattr(entrypoints, name)()
    assert observed == [(str(Path('/example/share/amr_base_ros/tools') /
                             (name + '.py')),
                         '__main__', '/example/share/amr_base_ros/tools')]
    assert sys.path == original


def test_import_path_restored_on_exit():
    original = sys.path[:]
    with patch.object(entrypoints, 'get_package_share_directory',
                      return_value='/example/share/amr_base_ros'), \
         patch.object(entrypoints.runpy, 'run_path', side_effect=SystemExit(2)):
        with pytest.raises(SystemExit):
            entrypoints.base_check()
    assert sys.path == original
