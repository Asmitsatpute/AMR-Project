#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
cd "$HOME/AMR/micro_ros_ws"
# Match the known laptop source revisions, rebuilding every artifact natively.
git clone https://github.com/micro-ROS/micro-ROS-Agent.git src/micro-ROS-Agent
git -C src/micro-ROS-Agent checkout --detach 7c932329ad5591ef23942ef1962534258c16b000
git clone https://github.com/micro-ROS/micro_ros_msgs.git src/micro_ros_msgs
git -C src/micro_ros_msgs checkout --detach b1ef85201e5545d3e07b73f4628bb15836062573
# Limit compiler parallelism for the 8 GB Jetson; never start a serial Agent.
export CMAKE_BUILD_PARALLEL_LEVEL=2
export MAKEFLAGS=-j2
colcon build --packages-select micro_ros_setup micro_ros_msgs micro_ros_agent --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DUAGENT_BUILD_EXECUTABLE=OFF -DUAGENT_P2P_PROFILE=OFF
source install/local_setup.bash
file install/micro_ros_agent/lib/micro_ros_agent/micro_ros_agent
ldd install/micro_ros_agent/lib/micro_ros_agent/micro_ros_agent
for repo in src/*; do printf '%s ' "$repo"; git -C "$repo" rev-parse HEAD; done
