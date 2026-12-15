# E-Bot dynamic PID candidate (ROS 2 Jazzy, domain 44)

Separate from `amr_dynamic_ws` and `amr_velocity_ws`. Not deployed. Retains the Room 2 DWB planner, 3 Hz path refresh, wait recovery, obstacle layers and drive interlock. No micro-ROS. Pair this bridge only with the included AmrRos firmware, not the original open-loop or older R2 build.

Requested limits: 0.12 m/s forward, 0.20 rad/s in-place (0.15 m/s simulation only). Wheel PID gains P/I/D 3.5/5/0.05; yaw gyro PID 22/35/0.35. PWM ceilings remain 20 forward and 45 turning. These caps may prevent reaching the requested speeds under load. Angular targets above 0.10 rad/s no longer multiply the initial PWM beyond 40. Wheel overspeed monitoring accounts for requested motion above 0.08 m/s over the recent sample window. The 180 ms command timeout, stall, imbalance, IMU and LiDAR checks remain. The timeout depends on a running firmware loop and is not a hardware emergency stop.

## Offline checks from this directory

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src
source install/local_setup.bash
python3 check.py  # includes a deliberate UNEVEN fault
python3 check_forward_guard.py
g++ -std=c++17 -Wall -Wextra -Werror -fsanitize=undefined test_ros.cpp -o /tmp/ebot-test-ros && /tmp/ebot-test-ros
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=216 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset ROS_STATIC_PEERS ROS_LOCALHOST_ONLY
python3 check_interlock.py
python3 sim_forward.py
```

The simulations use isolated ROS domains and ideal odometry, not physical motors. `start.sh` defaults to read-only hardware preview. Do not enable motor control until forward coverage, new localization, and low-speed supervised checks are verified. The last wall scan failed the coverage test and the recorded clockwise skid still trips UNEVEN. No goal is stored or replayed.
