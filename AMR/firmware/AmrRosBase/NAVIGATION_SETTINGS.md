# Command freshness, Nav2 progress and robot-specific settings

## Source-only update

User requested standard diff-drive continuous-command behavior, Nav2 Spin/progress information and Acrux-inspired settings with our tighter tolerances. Only AmrRosBase source and reference configuration changed. No upload, live parameter change, command, calibration or motor operation. Installed standalone waypoint firmware remains unaffected.

## 1. diff_drive_controller: fresh commands are not a fixed-duration run

ROS2 Jazzy diff_drive_controller default cmd_vel_timeout is0.5seconds. It compares the age of the latest velocity command to that timeout. It does not impose a20second maximum total drive lifetime. A controller continuously publishing fresh commands can drive beyond20seconds; once commands become stale it commands zero. This is a software command stop, not a guarantee of physical braking, emergency stopping or motion safety.

Source: https://control.ros.org/jazzy/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html

Our custom micro-ROS WHEELS protocol now follows the same freshness principle for DRIVE: no fixed total-duration cap, full command updates recommended10..20Hz,500ms watchdog still active. Replay/mismatched sessions do not refresh it. KEEP only sustains an already-active bounded local ANGLE; it cannot keep old wheel targets alive. STOP/disconnect/sensor/encoder/control faults still disable/disarm. A host repeatedly publishing an unchanged obsolete target CAN keep a robot moving: upstream intent freshness must also be checked, not replaced by a blind repeater. A valid fresh command is not proof of a clear path.

Native regression simulates60seconds of fresh DRIVE, verifies no20second expiry, then stops at500ms command loss. TURN and local ANGLE still expire at15seconds despite continuous fresh commands. These are offline state tests, not real motor-duration validation.

The actual diff_drive_controller is NOT installed/configured by this fragment. AmrRosBase already owns MCU wheel PID and uses a custom String protocol; a ROS2 hardware-interface/adapter is still required. Do not run two independent command owners/controllers against the same wheels.

## 2. Nav2 Spin action

Spin asks the Nav2 behavior server for an in-place rotation. spin_dist is relative angular travel in radians; negative requests clockwise rotation. The BT action's default time_allowance is10seconds. Finishing early ends the action; exceeding the allowance fails it. It is not a compulsory10second motor pulse.

Examples: -30degrees=-0.5235987756rad, -90degrees=-1.5707963268rad. At our requested maximum0.45rad/s, ideal constant-speed travel alone is about1.16s and3.49s respectively, before acceleration/deceleration/settling. A180degree turn requires at least6.98s at that request; actual friction/slip/ramping may take longer. Select allowances from measured completion, not these lower-bound calculations.

simulate_ahead_time (often2seconds) is collision lookahead, NOT spin duration. Nav2 goal-checker yaw tolerance belongs to navigation goal acceptance; it does NOT automatically change Spin's completion criterion. Do not invent a Spin tolerance parameter without checking the selected behavior implementation. Our local MCU ANGLE is a separate gyro-heading action with1degree tolerance and15s absolute deadline; its argument is absolute from calibration zero, unlike Spin's relative travel.

Source: https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/bt_plugins/actions/Spin/

config/spin_example.xml is an unselected reference, with10s allowance. No behavior tree is launched or installed by writing it. Collision-aware Spin requires valid TF/costmaps and a safe velocity adapter; it cannot be made safe merely by having an IMU.

## 3. Nav2 SimpleProgressChecker

Parameters inherited from Acrux/Nav2:
- required_movement_radius:0.5m.
- movement_time_allowance:10s.

The checker keeps a baseline pose/time. Moving beyond the required radius resets that baseline; insufficient movement beyond the allowed time fails progress. Therefore total driving can exceed10seconds if progress continues. This is not a total mission deadline, heading tolerance or command watchdog. A valid localized pose is required; encoder slip can create false apparent progress.

At0.15m/s,0.5m requires about3.33s ideally. At0.08m/s, about6.25s. Turns, slowdown, oscillation and obstacles affect this. SimpleProgressChecker measures positional movement; a long pure rotation may not count as progress during FollowPath. Nav2's separate Spin action has its own time allowance. Consider PoseProgressChecker only after defining/validating angular progress requirements; this update does not silently switch plugins.

Source: https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/controller_server/controller_server_plugins/simple_progress_checker/

## 4. Reference configuration and tolerances

File: config/nav2_commissioning.yaml. NOT a complete operational navigation setup.

| Setting | Chosen | Reason/status |
|---|---|---|
| ROS navigation control rate |20Hz|Acrux configured rate; does NOT change MCU wheel PID200ms|
| Required positional progress |0.5m|Acrux value; provisional for our low-speed platform|
| Progress allowance |10s|Acrux value; not a mission lifetime|
| Goal radius |0.05m|Our tighter existing estimated waypoint radius|
| Goal yaw |0.017453292519943295rad|Our1degree estimated acceptance|
| Stopped translation |0.01m/s|Existing wheel-stationary0.2rad/s times0.05m radius; measure noise/coast|
| Stopped rotation |0.05rad/s|Existing gyro stationary threshold; measure noise/drift|
| Goal checker |StoppedGoalChecker|Require near-zero measured velocity as well as pose|
| Stateful position latch |false|Keep checking XY during final rotation; deliberate difference from Acruxtrue|
| Requested forward speed |0..0.15m/s|Retain our lower bound; not Acrux0.5m/s|
| Requested yaw rate |+/-0.45rad/s|Retain our lower bound; not Acrux0.8rad/s|
| Smoother velocity timeout |0.5s|Additional host-side timeout; MCU watchdog still required|

No guaranteed physical5cm/1degree accuracy is claimed. Current localization is not externally validated, gyro drifts and encoder slip remains unresolved. StoppedGoalChecker thresholds are not a time dwell; the MCU local ANGLE has its separate settling logic. No global ROS dwell requirement is implemented by this fragment.

Simultaneous v0.15m/s and omega0.45rad/s would require one wheel about4.46rad/s with0.325m track/0.05m radius, exceeding our3rad/s ceiling. A future adapter MUST commonly scale both targets to preserve curvature, not forward these independent maxima directly. Firmware itself rejects targets beyond3rad/s. It must also handle STOP/settle/rearm mode changes and cannot blindly switch DRIVE/TURN in an active session. A commissioning Twist adapter is now available as tools/teleop_bridge.py and does common wheel scaling. It still requires explicit stop/settle/rearm on mode/direction changes, so it is not yet a seamless autonomous Nav2 adapter. The YAML is not active and cannot move hardware on its own.

Sources:
- Acrux ROS2 Humble configuration (pinned revision): https://github.com/rigbetellabs/acrux/blob/d61e23be444ed9015014c1b1f3abc4a40cbb9866/acrux_navigation/config/nav2_params.yaml
- Nav2 StoppedGoalChecker: https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/controller_server/controller_server_plugins/stopped_goal_checker/

## 5. PWM limits retained

8-bit Arduino duty command, range0..255:
- Forward/linear active drive:20..35 (~7.84..13.73percent).
- Angular TURN/ANGLE active drive:45..60 (~17.65..23.53percent), both rotation directions.
- Stop, fault, calibration and disabled output:0; enableLOW.

These are applied PWM bounds, not a request to always output the maximum. Linear PI and turning wheel P choose bounded outputs from measured wheel speed. They do not impose current, torque, speed or thermal limits by themselves. A forced minimum can cause startup steps and low-speed hunting. PWM duty is not reliably equivalent to a simple DC voltage under motor/load dynamics. No higher ceiling/minimum is introduced by this update.

## 6. Values requiring measurements on OUR robot

- Command500ms: measure end-to-end command jitter, packet gaps and host scheduling. Compute travel during detection delay plus measured stopping distance. At requested0.15m/s,500ms alone corresponds to7.5cm before coast; actual speed can differ.
- IMU freshness/sample gap100ms: record worst-case sensor service under CPU/USB/ROS load, electrical faults and motion. Do not relax without understanding missing angular travel.
- Hardware WDT requested2s: measure actual selected timeout, reset latency, enables/PWM through hang/reset and safe re-entry. Previous unexplained stall remains unresolved.
- Wheel control200ms and deadline300ms: measure loop timing and estimator/controller response before raising rate. Changing frequency requires retuning integral/derivative and estimator validation.
- Encoder missing1s, wrong-way2counts, jump allowance12rad/s+3counts, overspeed8rad/s, tracking error2rad/s/2s: measure startup pulse delay, minimum speed pulse spacing, noise, backlash, maximum credible speed and loaded transients. These are provisional, not universal AMR values.
- PWM20..35/45..60, feedforward and gains: measure breakaway versus steady duty in both directions, battery voltage/load/surface, current and temperature. No blind transfer from Acrux motors or ESP32 PWM resolution/frequency.
- Target slew1.5rad/s²: measure physical acceleration/deceleration, slip and current. A forced PWM floor can defeat smooth physical acceleration despite a smooth target.
- Goal5cm/1degree, stopped0.01m/s/0.05rad/s and dwell300ms: independently measure endpoint, heading, coast distance, estimator noise and settling; do not equate telemetry with physical accuracy.
- Track0.325m, radius0.05m,96ticks/rev: check effective loaded rolling radius, tire compression, skid-steer effective track and signed decoder counts. Keep measured geometry distinct from empirical slip corrections.
- Gyro bias/temperature drift and accelerometer scale/bias: earlier stationary magnitude~1.114g is unresolved. Current1.5g mount acceptance is a protection relaxation, not calibration.
- Current/voltage/temperature/E-stop limits: require actual sensing, BMS/driver/motor/wire/fuse ratings and stopping architecture. No verified hardware means no claimed monitoring.
- Host navigation progress0.5m/10s and action/mission allowances: measure actual worst-case valid slow travel/rotation. Keep clear distinction between a healthy long task and a stalled task.

No firmware-only parameter establishes safe human separation or certified emergency stopping. See SAFETY.md for mandatory battery-off and powered commissioning gates.
