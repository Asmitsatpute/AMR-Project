# Orin Nano / UNO R4 WiFi — ROS 2 Jazzy over direct USB serial

The UNO was flashed with AmrSerial (upload.log). No micro-ROS Agent or startup service. ~/AMR is untouched. Do not run both serial stacks.

## Mapping and navigation

Installed ROS packages: dependencies.txt. Start each shell with:

```bash
cd ~/amr_jazzy_ws
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
```

Stop the bridge/launch before sensor checks. With motor power disconnected:

```bash
python3 sensors.py wheels  # interactive; one forward turn each, left first
python3 sensors.py gyro    # optional recalibration; keep still for 16 seconds
```

`gyro.yaml` is applied by robot.launch.py. Raw acceleration was 10.94 m/s² while stationary. No accelerometer correction inferred from one pose. EKF uses /wheel/odom wheel velocity, lateral zero and yaw rate, plus /imu/data bias-corrected yaw rate only. /odom is filtered and EKF owns odom -> base_link. SLAM or AMCL owns map -> odom.

Four-wheel skid steer, rear left/right encoders only. base_link is the floor projection midway between axles (245 mm wheelbase). Effective rotation centre and 325 mm track need powered validation for turn slip. The default laser_z is 0.245 m (200 mm deck + 45 mm scan offset; overall height 260 mm). Upright forward A1 centred over the front axle: X +122.5 mm, Y 0. Both costmaps use the same bounding rectangle: X from -172.5 mm to +207.5 mm, Y ±190 mm. The 365 mm chassis has 85 mm front overhang and the 100 mm rear wheels extend 15 mm past its rear. Supply laser_x, laser_y, laser_z, laser_yaw, laser_roll, laser_pitch in metres/radians relative to base_link (X forward, Y left, Z up) to both launches. Verify IMU +Z up. No powered commissioning yet. The old stationary map predates the geometry change. Remap before navigation. Previous test: planning between free cells succeeded, but the origin overlaps obstacle inflation. Check nearby obstacles, self-returns and mount pose before powered use. Do not reduce footprint just to pass planning.

Stationary checks (motor input remapped away from Nav2):

```bash
ros2 launch ./robot.launch.py mode:=mapping motor_topic:=/unused_test_input
# In another sourced terminal, after surveying the area:
ros2 run nav2_map_server map_saver_cli -f "$PWD/maps/site"
# Stop mapping with Ctrl+C before starting navigation. Wait for serial devices to release.
ros2 launch ./robot.launch.py mode:=navigation map:=$PWD/maps/stationary.yaml motor_topic:=/unused_test_input
```

Use RViz2 with fixed frame `map`, Map `/map`, LaserScan `/scan`, TF. In navigation set 2D Pose Estimate within 60 seconds of startup. Check `/scan` if map TF is absent. Use site.yaml after making a full map. For commissioned operation omitting motor_topic remapping connects `/cmd_vel` directly to the UNO; do not send goals before hardware validation. Nav2 uses NavFn, forward-only regulated pure pursuit, and NavigateToPose with replanning. Do not run lidar.bash while robot.launch.py owns the A1.

## Offline build and test

```bash
cd ~/amr_jazzy_ws
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src
source install/local_setup.bash
python3 check.py
~/.local/bin/arduino-cli compile --jobs 2 --fqbn arduino:renesas_uno:unor4wifi --output-dir "$PWD/bin" firmware/AmrSerial
```

In Arduino IDE open `firmware/AmrSerial/AmrSerial.ino`, select UNO R4 WiFi (Renesas UNO 1.6.0), Verify. The sketch includes the local AmrWire32 driver and MPU reader from ~/AMR. Do not add stock Wire. Build output is not hardware validation.

## Hardware and interface

Left motor RPWM/LPWM/EN D6/D9/D7; right D10/D11/D8 (LPWM forward). Encoders A/B D2/D4 left and D3/D5 right, rising A, 96 counts/revolution. MPU on SDA/SCL, address 0x68 or 0x69. Wheel radius 50 mm, track 325 mm.

For standalone testing use `ros2 run amr_serial bridge` in the sourced workspace. Port defaults to the detected UNO by-id path; override with `--ros-args -p port:=/dev/ttyACM0`. Close Serial Monitor first. Serial is 115200 baud.

- `/cmd_vel` geometry_msgs/Twist, linear.x (m/s), angular.z (rad/s). Inherited kinematics: forward up to 0.15 m/s, arcs without wheel reversal, in-place turns up to ±0.45 rad/s. Straight reverse supported (B on the laptop panel, PWM 20); no reverse arcs. Continuous input required (e.g. 10 Hz); previous 500 ms command expiry retained. Zero stops. Each received command is sent once.
- Open-loop PWM, not calibrated velocity regulation. D (forward/arcs/straight reverse) 20–45 per moving wheel; T (spin) 45–65 magnitude. USB lines: `D left right` or `T left right` signed PWM, newline terminated. No arming handshake; nonzero commands can drive immediately. The original micro-ROS fault/arming state machine is not part of this sketch.
- `/encoder_ticks` Int32MultiArray [left,right], `/odom` nav_msgs/Odometry from wheel counts only, `/imu/data_raw` sensor_msgs/Imu (m/s² and rad/s, no orientation). Reports at 20 Hz, host receipt timestamps. Restart bridge after board reset. The standalone bridge does not fuse or localize; use the full launch above.

The prior ~/AMR/PWM_UPLOAD_STATUS.md notes intermittent left-wheel feedback loss. Resolve this before powered testing. Sensor feedback is not used to correct motor output.
