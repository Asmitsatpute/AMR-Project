"""Check operator gate without launching any processes."""
import importlib.util
from pathlib import Path

import pytest
from launch import LaunchContext


def test_teleop_launch_refuses_without_explicit_mapping_confirmation():
    path = Path(__file__).resolve().parents[1] / 'launch/teleop.launch.py'
    spec = importlib.util.spec_from_file_location('gamepad_launch_test', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    context.launch_configurations['mapping_verified'] = 'false'
    with pytest.raises(RuntimeError, match='verify mapping'):
        module._start(context)
