# ROS2 teleop — AmrRosBase

## Latest transport fix and correct keyboard tool

Bounded SCI9 TX fix is installed; full-firmware battery-off UART-fault/WDT-recovery tests, restored normal calibration/zero teleop and60s stability check passed. See UART_FIX.md for current evidence. Battery last confirmedDISCONNECTED; no powered retry after fix, no automatic arm. Use tools/teleop_keyboard.py described below. Installed stock teleop_twist_keyboard2.4.1 ignores repeat_rate/key_timeout; those previous instructions were incorrect and are superseded. Earlier powered forward startup lost all telemetry; original root cause remains unproven, so do not blindly resume powered testing.

## Installed/live state (2026-12-12)

User confirmed AMR USB connected, motor battery disconnected and explicitly authorized firmware upload with ROS2 teleop support. AmrRosBase compiled/uploaded to UNO R4 WiFi /dev/ttyACM0 (142120bytes flash,23216globals). Micro-ROS Agent started. Live B1/I1/S1 topics recovered; stationary CAL passed. Four native suites,9 Python tests and isolated ROS2 fake-firmware integration passed. Agent log: /tmp/amr-ros-base-agent.log.

Battery-off real-MCU ZERO test passed: explicit ARM0/ARM1/ZERO handshake, stale Twist input caused STOP/disarm, pausing the bridge caused MCU COMMAND_TIMEOUT at about502ms. No WHEELS or ANGLE command was sent in that test; all targets/PWM/ticks remained0. Evidence: results/live-teleop-zero-20261212-121902.json. This intentionally induced fault was inspected as the expected test result, explicitly cleared battery-off, and final telemetry was disarmed/zero/faultNONE/calibrated/fresh.

Core WDT selected timeout is2796ms for a2000ms request. That register/library-derived value is not an independently measured physical reset time. Hardware-hang/reset outputs remain unvalidated. No powered movement was tested with this firmware. Do not infer powered-test authorization from a successful zero test.

## Start ROS2 communication

Terminal1, if Agent is not already running (only one serial owner):

```
source /opt/ros/jazzy/setup.bash
source ~/micro_ros/install/setup.bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0 -b 115200 -v4
```

Terminal2, teleop bridge:

```
source /opt/ros/jazzy/setup.bash
python3 ~/Arduino/AmrRosBase/tools/teleop_bridge.py
```

Bridge claims an idle session but NEVER automatically arms, clears faults or calibrates. Wait for `IDLE: session owned`. A foreign session/armed controller blocks startup; do not launch another command owner to override it.

Terminal3, project-local focus-aware keyboard window:

```
source /opt/ros/jazzy/setup.bash
python3 ~/Arduino/AmrRosBase/tools/teleop_keyboard.py
```

This Qt window publishes zero on /cmd_vel at20Hz while idle. Click ARM, stay still until ARMED_IDLE, then hold I/Up forward, J/Left left rotation, L/Right right rotation; U/O forward arcs. Release the held key, K/Space/STOP or window focus loss sends zero/STOP/disarm. Changing direction while another motion key is held stops rather than reverses. Rearm for each new segment. Input requests0.1m/s or0.3rad/s; firmware/bridge limits still apply. Start a new segment within the5s armed-idle window. A fake-publisher offscreen test verified startup zero/no automatic arm, explicit false/true handshake, held-key mapping, key-release and focus-loss stops. This is not a safety-rated deadman/E-stop. Use the independent physical disconnect if telemetry disappears.

Optional terminal alternative to the GUI ARM button (grants motor permission; do NOT run with battery connected until a separately authorized secured powered test):

```
source /opt/ros/jazzy/setup.bash
ros2 topic pub --once /amr/teleop/arm std_msgs/msg/Bool '{data: false}'
ros2 topic pub --once /amr/teleop/arm std_msgs/msg/Bool '{data: true}'
```

Stay at zero until bridge prints `ARMED_IDLE`. Then switch keyboard terminal and send a NEW motion command within5seconds. Nonzero Twist during arming cancels it. Holding/repeating true cannot rearm after a stop; explicit false then true required each new segment. This is intentional commissioning behavior, not seamless production teleoperation.

Keyboard supported commands:
- i: forward.
- u/o: forward left/right arcs, subject to kinematic/forward-only restrictions.
- j/l: in-place left/right rotation.
- k/space as supported by teleop_twist_keyboard: zero/stop. Any zero after movement disarms.
- Reverse translation is NOT commissioned and is rejected, not silently converted to forward.

Input body requests clamp to0..0.15m/s and+/-0.45rad/s. Wheel targets are commonly scaled to3rad/s, preserving feasible curvature. Forward arcs that require an inner wheel to reverse are rejected. Unsupported Twist axes or nonfinite values stop/disarm. DRIVE versus pure TURN, or opposite turn direction, requires stop, settling and an explicit new arm; there is no automatic powered direction switch.

A0.3second gap in incoming Twist causes bridge STOP; it does not replay an old target forever. If bridge itself freezes/dies, the MCU500ms command watchdog remains. TURN remains15s maximum; DRIVE can continue while full fresh commands and all safety checks remain valid. Physical disconnect remains primary backup for software/driver failures.

Explicit ROS stop (unconditional disable, no arming):

```
ros2 topic pub --once /amr/teleop/stop std_msgs/msg/Bool '{data: true}'
```

Observe:

```
ros2 topic echo /amr/teleop/status
ros2 topic echo /amr/base/feedback std_msgs/msg/String --qos-reliability best_effort
```

Ctrl+C in bridge attempts STOP and disarmed-session RELEASE while ROS is still alive. A hard kill cannot guarantee that, so use explicit stop/physical disconnect as needed. Session release does not clear faults or calibration. A lost MCU session/reset requires bridge restart plus new operator arm; it never automatically resumes.

## Battery-off calibration and fault recovery

Stop bridge with Ctrl+C first so it releases ownership. Keep battery disconnected and sensor/robot stationary/level. Then:

```
python3 ~/Arduino/AmrRosBase/tools/base_check.py --calibrate --battery-disconnected
```

For an INSPECTED fault only, perform a separate explicit --clear-fault --battery-disconnected session before calibrating. No automatic fault clearing exists in bridge. An unresponsive MCU/Agent requires investigation, not repeated blind arm attempts. The prior unexplained stall is not declared resolved by this update.

## IMU investigation after teleop completion

Read-only10s stationary capture: results/imu-stationary-20261212-121953.json.180unique samples, invalid0, I2C errors0. Mean acceleration10.9570m/s2=1.1173g, magnitudeSD0.01567m/s2. Axis means(1.3755,-0.3502,10.8647)m/s2. Raw gyro means(0.01597,0.06456,-0.00379)rad/s; local yaw uses calibrated gyroZ. Heading fresh1/faultNONE/disarmed/PWM0 in final snapshot.

The accelerometer norm remains about11.7percent above gravity if truly stationary. Tilt cannot explain norm inflation; gyro calibration cannot fix acceleration bias/scale. One pose cannot identify the3-axis offsets and scale factors. No arbitrary normalization, altered range assumption or raised acceptance threshold was applied. Correct next step: independently verified stationary known-axis poses (ideally six), driver readback/configuration checks and physical sensor/power inspection. Do not force heavy chassis/gearboxes to obtain orientations; assess whether the breakout can be safely detached with motor power disconnected.

Reported lifetime max sample interval187ms includes pre-calibration connection startup; it is not proof of a gap during the zero-only test. Full record retained, not hidden. Acquisition timing while armed still has100ms freshness protection. Raw sensor data and long-duration motion/stall investigation remain necessary.

Read-only evidence capture tool:

```
python3 ~/Arduino/AmrRosBase/tools/imu_stationary_check.py --battery-disconnected --seconds 10
```

This tool sends NO commands, cannot calibrate and requires disabled outputs. It never silently rescales data. No claim of corrected accelerometer accuracy or safe autonomous navigation is made.
