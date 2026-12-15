#!/usr/bin/env bash
set -eo pipefail
cd "$HOME/AMR"
sha256sum -c results/setup/source-sha256.txt > results/setup/source-verification.log
bash firmware/AmrRosBase/tests/run_tests.sh 2>&1 | tee results/setup/offline-tests.log
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --packages-select amr_base_ros --executor sequential 2>&1 | tee ../results/setup/ros-package-build.log
colcon test --packages-select amr_base_ros --event-handlers console_direct+ 2>&1 | tee ../results/setup/ros-package-test.log
colcon test-result --verbose 2>&1 | tee ../results/setup/ros-package-test-result.log
source install/local_setup.bash
ros2 pkg executables amr_base_ros | tee ../results/setup/ros-executables.txt
for tool in teleop_bridge watch_data base_check imu_stationary_check; do
  ros2 run amr_base_ros "$tool" --help
 done > ../results/setup/ros-entrypoints-help.log
# Validate launch arguments without starting a ROS node.
ros2 launch amr_base_ros monitor.launch.py --show-args > ../results/setup/monitor-launch-args.log
python3 - <<'PY'
from pathlib import Path
import hashlib
from ament_index_python.packages import get_package_share_directory
canonical = Path.home() / 'AMR/firmware/AmrRosBase/tools'
installed = Path(get_package_share_directory('amr_base_ros')) / 'tools'
for source in sorted(canonical.glob('*.py')):
    assert hashlib.sha256(source.read_bytes()).digest() == hashlib.sha256((installed/source.name).read_bytes()).digest(), source
print('Installed tools match canonical source: PASS')
PY
cd "$HOME/AMR"
sha256sum -c results/setup/source-sha256.txt > results/setup/source-verification-after-tests.log
tar --exclude='__pycache__' --exclude='*.pyc' -czf backups/initial-source-snapshot.tar.gz firmware arduino/libraries ros2_ws/src
