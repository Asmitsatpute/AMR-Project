"""Load existing commissioned kinematics; never maintain a second implementation."""
import importlib.util
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory


def load_kinematics():
    name = 'amr_gamepad_teleop._canonical_teleop_policy'
    if name not in sys.modules:
        path = Path(get_package_share_directory('amr_base_ros')) / 'tools/teleop_policy.py'
        spec = importlib.util.spec_from_file_location(name, path)
        module = importlib.util.module_from_spec(spec)
        sys.modules[name] = module
        try:
            spec.loader.exec_module(module)
        except Exception:
            del sys.modules[name]
            raise
    return sys.modules[name]
