# AMR ROS 2 Workspace

Autonomous mobile robot development on NVIDIA Jetson Orin Nano 8GB.

This repository brings together robot firmware, ROS 2 workspaces, control experiments, maps, and recorded test results.

## Platform

- NVIDIA Jetson Orin Nano 8GB
- Ubuntu Linux
- ROS 2
- Arduino firmware and micro-ROS

The ROS distribution and dependencies depend on the workspace being used.

## Workspaces

| Folder | Purpose |
| --- | --- |
| `AMR/` | Main AMR development files, Arduino libraries, and test results |
| `amr_dynamic_ws/` | Dynamic control development |
| `amr_dynamic_pid_ws/` | Dynamic PID control development and firmware |
| `amr_velocity_ws/` | Velocity control, turn and yaw tests, and firmware |
| `amr_jazzy_ws/` | ROS 2 Jazzy development files |
| `amr_backups/` | Saved project backups |

## Firmware and test files

The project includes firmware source, compiled firmware files, Python and C++ test programs, and recorded robot measurements.

Test results include velocity, encoder, turn, and yaw experiments.

## Build commands

Run these commands inside the ROS 2 workspace you want to build, using the ROS distribution installed on your Jetson.

```bash
# Replace <distribution> with your installed ROS distribution.
source /opt/ros/<distribution>/setup.bash

# Run from a workspace containing a src directory.
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Check each workspace's dependencies and configuration before building.

## Hardware setup

Before running the robot, check the connected controller, sensor connections, serial device paths, and firmware version.

Review the selected launch files and control parameters before commanding motion.

## Complete Jetson backup

A complete archive of all six original project folders is available in
[Complete Jetson AMR backup](https://github.com/Asmitsatpute/AMR-Project/releases/tag/jetson-backup-1).

Download `AMR-project-20261215-101933.tar.gz` under **Assets**.

The archive includes build outputs and nested Git history.

## Download the project

Click **Code → Download ZIP** to download the repository files without Git history.
