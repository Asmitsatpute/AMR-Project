#!/usr/bin/env bash
# Build only: never executes the Agent or opens a serial port.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
cd "$HOME/AMR/micro_ros_ws"
export CMAKE_BUILD_PARALLEL_LEVEL=2
export MAKEFLAGS=-j2
colcon build --packages-select micro_ros_setup micro_ros_msgs micro_ros_agent --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DUAGENT_BUILD_EXECUTABLE=OFF -DUAGENT_P2P_PROFILE=OFF 2>&1 | tee "$HOME/AMR/results/setup/agent-build-resumed.log"
source install/local_setup.bash
file install/micro_ros_agent/lib/micro_ros_agent/micro_ros_agent
ldd install/micro_ros_agent/lib/micro_ros_agent/micro_ros_agent
ros2 pkg executables micro_ros_agent
