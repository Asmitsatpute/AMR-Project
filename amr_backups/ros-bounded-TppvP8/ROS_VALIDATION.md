# E-Bot velocity workspace — bounded ROS validation

Only pair `firmware/AmrRos` (`bin-ros/AmrRos.ino.bin`) with this version of `src/amr_serial/bridge.py`. The original combined ground-test firmware is not a ROS bridge. The smooth COMBINED2 binary and previous ROS sources are in `~/amr_backups/combined2-ONp6jB` on the Jetson. Do not run other serial owners, the dynamic stack, or micro-ROS simultaneously.

## Operating boundary

- Domain 43. `./start.sh preview` is the default: serial receive only. No motor subscription or serial command writes. Establish `/drive_status` READY and fresh `/wheel_control`, `/encoder_ticks`, `/imu/data`, `/wheel/odom`, `/scan`, and `/odom` first. Reinitialize the Room 2 pose from a fresh 2D Pose Estimate, TF and live scans. Never reuse the pre-calibration pose.
- `./start.sh drive` is motor-capable: requires separate authorization, an operator at the physical disconnect, an unobstructed test area and no other command sources. Not for unattended navigation. No automatic goal or pose is supplied. Do not run during bench checks.
- This build permits **one bounded motion segment** after 1.5 s stationary with a healthy gyro. It does not support multi-segment routes. The first stop, trip, turn reversal or drive/spin mode change locks out further motion until the controller is reset. Stop the launch and disconnect motor power before resetting. Do not auto-rearm. Inspect `/drive_status` and the physical robot before deciding on a new trial. A ROS command is not a physical emergency stop.
- Forward only, 0.060 m/s maximum and 0.100 rad/s maximum. The bridge accepts planar unstamped `Twist`; tight arcs become turns in place. Straight 0.060 m/s and pure ±0.100 rad/s are the only nominal calibration points. Lower speeds, curves and the integrated controller still require ground testing. The fixed imbalance and yaw limits can interrupt curves.
- Firmware requires fresh commands within 180 ms. Repeated commands cannot extend the 3 s segment or reset the 55/32 tick, stall, direction, yaw or imbalance trips. ROS stops on stale telemetry. Loss of feedback or a stop requires operator review, not an automatic retry. The EKF uses gyro yaw rate, not wheel-derived yaw rate, because the wheels slip during turns.

## Diagnostics

`N1 V/W left right` carries wheel targets in mrad/s. `R1` telemetry carries state, encoder ticks L/R, targets L/R, measured speeds L/R, applied PWM L/R, IMU validity and six IMU values scaled by 1e6. `/wheel_control` remains targets, measured speeds, signed PWM. `/drive_status` is a String. The serial bridge rejects legacy telemetry. Preview does not arm the board.

Offline checks on Jetson: source ROS Jazzy, run `colcon build --base-paths src`, source `install/local_setup.bash`, then `python3 check.py` (pseudo-terminal, no physical USB), and `g++ -std=c++17 -Wall -Wextra -Werror -fsanitize=undefined test_ros.cpp -o bin-ros/test_ros && bin-ros/test_ros`. Firmware compile only: `~/.local/bin/arduino-cli compile --jobs 2 --fqbn arduino:renesas_uno:unor4wifi --output-dir "$PWD/bin-ros" firmware/AmrRos`.
