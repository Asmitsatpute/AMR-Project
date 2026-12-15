# AmrRosBase — UNO R4 WiFi micro-ROS commissioning firmware

## Latest Jetson source-only change: requested PWM limits +5

Operator approved linear PWM 25..40 (formerly20..35) and angular PWM50..65 (formerly45..60). Updated BaseSafety.h bounds and AngleControl.h turn bounds, with regression assertions for exact limits, saturation and zero outputs. Controller gains, feedforward, slew, direction/session gates, command watchdogs, encoder fault checks and zero/STOP behavior are unchanged. The existing40-PWM angular calculation baseline is deliberately unchanged; the new50-PWM minimum clamps its result.

This is a source/build change only: NOT uploaded, NOT powered-tested, and NOT a fix for the live ENCODER_MISSING fault. The MCU still runs the previously uploaded20..35/45..60 firmware and retains the inspected encoder fault. Historical build/status paragraphs below do not describe this new source artifact. Higher minimum PWM can increase startup drive and coasting; it is not a speed/current limit or proof that an encoder fault is resolved.

The left manual forward/back check produced changing counts on BOTH sides (left2..62, right74..132), so it did not isolate the left encoder or exclude crosstalk/coupling/chassis movement. A one-wheel-at-a-time check is still required, without forcing a resistant gearbox. Do not clear/rearm simply to retry with higher PWM.

Existing results/setup pulse scripts were created for earlier limits; some explicitly reject PWM above35. They are historical test harnesses, not automatically compatible with this new source. Review and separately authorize any hardware validation before reusing them. Laptop source remains unchanged; this revision is maintained in the Jetson AMR workspace.

## Latest: late-ZERO expiry race patched and uploaded

Battery-off upload succeeded2026-12-12 after USB recovery (142424flash/23216globals). BaseSafety::zero now enforces tick/expiry first and accepts an authenticated late ZERO only when already fault-free DISARMED, without renewing command time, restoring arming permission, satisfying the next zero handshake or clearing faults.5s armed-idle and500ms command watchdog remain unchanged. Native regression reproduced the old failure before the fix; six native suites/sanitizers and9 Python tests passed. Live battery-off calibration and tests/live_late_zero.py passed: queued ZERO at5s expiry causes no INVALID_COMMAND, remains disarmed/PWM0, new explicit ARM0/ARM1/ZERO works. Evidence results/late-zero-20261212-141920.json. No WHEELS/ANGLE/nonzero command sent. Agent running; controls remain closed, battery last confirmedDISCONNECTED. Bounded UART fix below remains installed.

## Latest: bounded UART fix installed and full-firmware recovery tests passed

See **UART_FIX.md**. Replaced project TX's unbounded core Serial.write dependency with board-specific bytewise SCI9 polling,1ms/4096-poll wait guards and200ms frame budget. No global core/library edits. Transport failure disables/latches fault26TRANSPORT_TX; reconnect never clears/rearms. Battery-off forced-zero FULL firmware tests passed stuck-ready/stuck-completion UART failures plus deliberate CPU hang/WDT reset/ROS recovery. Normal firmware restored (142392flash/23216globals); diagnostic commands excluded. Stationary CAL, real zero-only teleop/watchdog and60s capture passed; finalDISARMED/faultNONE/calibrated/fresh/targetsPWM0. Max sensor interval46ms/I2Cerrors0. Controls remain stopped; Agent running. Motor battery last confirmedDISCONNECTED. Original powered incident is not conclusively attributed; no post-fix powered test performed. Accelerometer norm remains1.1157g, uncorrected.

Use **tools/teleop_keyboard.py** (focus-aware Qt keyboard), NOT the installed stock teleop_twist_keyboard2.4.1 with repeat_rate/key_timeout: those parameters are unsupported in that installed version. See TELEOP.md. Historical status sections below are superseded where they conflict with this latest entry.

## Latest battery-off verification state

USB power cycle recovered the earlier IMU_NOT_FOUND state. After three passive reconnect tests and inspected timing-fault recovery, stationary CAL passed. A60s stationary run and repeated restored-firmware ZERO teleop/input-loss/MCU-timeout checks passed; final DISARMED/faultNONE/calibrated/fresh/targetsPWM0. Encoder/IMU read-only terminals, teleop bridge and keyboard are open; no nonzero motion requested. Last-confirmed motor batteryDISCONNECTED. See WATCHDOG_CHECK.md for evidence. Hardware WDT reset was demonstrated in a zero-output diagnostic, but external reset glitches/energized-enable/driver behavior remain unqualified. Original intermittent stall and accelerometer bias/scale remain unresolved. No powered test performed; next step can only be a separately authorized secured wheels-raised supervised commissioning test, not floor/autonomous operation.

**UPLOADED2026-12-12 with motor battery disconnected. ZERO-only live ROS tests passed; powered motion NOT tested.** Added tools/teleop_bridge.py for explicit-arm ROS2 Twist control. See **TELEOP.md** for exact commands, limits and evidence. Existing standalone sources remain unchanged, but installed board firmware is now AmrRosBase, replacing AmrWaypointTest. Latest standalone mission success is historical, not validation of this integration. Motor battery last confirmed DISCONNECTED.

Live stationary calibration passed. Zero-only handshake/input-loss STOP/MCU500ms command timeout passed with all targets/PWM0. The deliberately induced timeout fault was inspected/cleared; final state DISARMED/faultNONE/calibrated/fresh. Core WDT selected2796ms for requested2000ms; physical CPU-hang reset behavior remains untested. IMU investigation confirms stationary acceleration1.1173g (about11.7percent high); not corrected by gyro CAL. Six-pose calibration/independent sensor checks still needed; no threshold bypass or arbitrary normalization applied.

## Scope and ownership

Arduino owns encoder capture, gyro calibration/integration, wheel feedback, actuator permission, local bounded angle actions, fault latching and watchdogs. Laptop ROS2 owns navigation, routes, localization and high-level motion decisions. There is no fixed waypoint mission in this sketch. No obstacle sensing or autonomous recovery is added.

Transport reuses the existing USB115200 micro-ROS fixes: bytewise UART writes, idempotent Serial initialization, persistent executor allocator, disarm before teardown, project-local AmrMicroRosUsb and AmrWire32. Stock Wire and AmrWire32 must never be linked together. No Serial.print on the XRCE port.

Strings remain a deliberate32KB-RAM tradeoff. New versioned topics prevent old standalone or micro-ROS tools from accidentally driving this firmware. This is not a standard ros2_control hardware interface. Firmware uses its versioned String protocol; tools/teleop_bridge.py now subscribes to geometry_msgs/Twist on /cmd_vel and adapts safe commands with explicit arm/session gates. This commissioning bridge is NOT a complete Nav2 motion adapter: stop/settle/rearm is still required for mode/direction changes.

## Files

- AmrRosBase.ino: hardware, signed GPIO drive, sensor/control scheduling, micro-ROS lifecycle, telemetry and hardware watchdog.
- BaseSafety.h: host-testable actuator state machine, limits, PID and first-fault records.
- BaseProtocol.h: strict bounded command parser, exact integer/session/sequence fields.
- AngleControl.h: copied latest waypoint gyro/heading controller,1degree tolerance,1.5g upper acceleration, bidirectional45..60 turning.
- Mpu6050.h: copied identity-dependent MPU6050/MPU6500-compatible driver.
- SpeedEstimator.h: copied rear encoder hybrid estimator.
- tools/base_check.py: monitor by default; explicit battery-off calibration, inspected fault-clear or STOP. NEVER sends ARM/WHEELS/ANGLE.
- tools/protocol.py: telemetry schemas/parser, state/fault names.
- tests/:6 native suites,9 Python tests, mock hardware/ROS headers, plus explicit battery-off live diagnostic scripts. Mocks do not emulate real hardware timing/reset or middleware allocation; hardware evidence is documented separately in UART_FIX.md.
- SAFETY.md: implemented safeguards, limitations and battery-off acceptance plan.

## Build

Board `arduino:renesas_uno:unor4wifi`, installed core1.6.0, Arduino IDE2.3.11. Dependencies: project-local AmrMicroRosUsb, AmrWire32 and core WDT. Do not alter the original installed micro_ros_arduino or core libraries.

```
arduino-cli compile --fqbn arduino:renesas_uno:unor4wifi ~/Arduino/AmrRosBase
```

The core WDT library emits an architecture-metadata warning (`renesas` vs `renesas_uno`); the actual UNO R4 build links successfully. That does not establish correct physical watchdog behavior. RAM is tight: output messages share one512-byte serialization buffer; commands have128-byte capacity (maximum127 characters). rcl_publish is synchronous serialization; the shared buffer is never modified concurrently. Oversized/embedded-NUL commands fail closed. Telemetry truncation raises INTERNAL instead of overrunning memory.

## Offline verification

```
bash ~/Arduino/AmrRosBase/tests/run_tests.sh
```

Latest offline verification:6 native suites (state/protocol/PID, heading, IMU, bounded TX, full sketch, forced-zero diagnostic isolation), sanitizer checks and9 Python tests passed. UNO R4 WiFi compilation:142392bytes flash,23216bytes globals,9552bytes reported remaining. Includes stuck UART/frozen-clock/error latching, no automatic rearm and normal-build rejection of deliberate-hang commands. Native mocks do not emulate actual peripheral timing or middleware allocation; separate battery-off live UART/full-firmware reset evidence is in UART_FIX.md.

## Hardware and retained controls

| Function | Left | Right |
|---|---|---|
| Rear encoder A/B | D2/D4 | D3/D5 |
| RPWM/LPWM | D6/D9 | D10/D11 |
| Joined enables | D7 | D8 |

I2C: SDA/A4, SCL/A5,100kHz,3ms per-transfer timeout. Identity0x68/0x70 only. IMU sensor axes must be +X forward/+Y left/+Z up. MPU6500-compatible identity is not chip-authenticity proof.

Physical forward: left RPWM/right LPWM. Positive yaw: left backward/right forward. Negative yaw: left forward/right backward. Encoders normalized forward-positive;96A-rising counts/revolution, radius0.05m, track0.325m. Integer counters are not reset when arming or changing control phase. Differences use modulo32-bit arithmetic; an odometry consumer must handle rollover and MCU/session restart.

DRIVE wheel targets0..3rad/s, Kp1/Ki2/Kd0, FF at3rad/s20.7left/19.6right; activePWM20..35. TURN/ANGLE signed opposite targets, clockwise wheelKp7/anticlockwise6, activePWM45..60. Stop/fault/calibrationPWM0. Turning uses the existing40PWM P baseline, not a new feedforward calibration. No earlier FF35 motor-starting experiment is silently adopted.

Both wheels have a provisional target slew bound1.5rad/s²; zero requests remove drive without waiting for the ramp. This bounds target change, NOT physical acceleration: forced minimum PWM can still cause a startup step. Wheel controller remains200ms, preserving estimator/tuning assumptions rather than claiming unvalidated50Hz control. IMU samples about50Hz. Actual motion and fine low-speed tracking remain unvalidated.

## Topics

All `std_msgs/msg/String`, best effort, volatile; command keep-last1. Node `/amr_ros_base`.

| Topic | Direction | Rate |
|---|---|---|
| /amr/base/command | Host to MCU | Motion updates recommended10Hz |
| /amr/base/feedback | MCU to host | Up to20Hz |
| /amr/base/imu | MCU to host | Up to20Hz |
| /amr/base/status | MCU to host |2Hz and fault-code change |

Publication rates are requested maxima, not guaranteed real-time delivery. Best-effort telemetry may lose samples. Fault snapshot repeats in status so a single lost event is not the only evidence. No legacy topic or30-field decoder is changed; this is a distinct20-field B1 interface.

## Continuous driving and Nav2 reference settings

Updated source: DRIVE no longer expires after20seconds. Fresh complete WHEELS commands sustain it;500ms command-age, sensor/encoder/control faults and explicit STOP still disarm. A separate KEEP heartbeat cannot sustain old wheel targets. TURN/ANGLE remain15s bounded local actions; idle arming remains5s. This changes source only, not the currently installed waypoint firmware. No motion was performed.

`config/nav2_commissioning.yaml` is a source-only Jazzy parameter FRAGMENT, not a complete bringup or an active parameter change. It adopts Acrux20Hz controller frequency and0.5m/10s progress checks, with OUR tighter0.05m/1degree goal tolerances. StoppedGoalChecker additionally requires velocity below0.01m/s and0.05rad/s, matching the scale of existing stationary checks; physical noise/coasting must validate them. Unlike Acrux's stateful goal checker, stateful:false rechecks position during final rotation. Our lower0.15m/s and0.45rad/s motion requests remain; do not copy Acrux0.5m/s/0.8rad/s hardware limits.

`config/spin_example.xml` shows Nav2 Spin's10s action allowance. This timeout is NOT a progress-checker timeout or whole-mission time limit. The1degree Nav2 goal-checker setting does NOT automatically set a Spin action's completion criterion. Local MCU ANGLE retains its own1degree estimated tolerance and15s deadline. See NAVIGATION_SETTINGS.md for sources, measurement requirements and integration gaps.

## Session protocol

Unconditional motor-disable request:

```
STOP
```

Other commands:

```
V1 token session sequence OPERATION [arguments]
```

- `token`: current MCU connection nonce from status. Changes after entity recreation or RELEASE; best-effort cold-boot value mixes A0 noise/timing. It is NOT cryptographic, globally unique or a guaranteed persistent boot counter.
- `session`: host-generated random nonzero32-bit value, new on each ownership session.
- `sequence`: strictly increasing1..4294967295; no sequence wrap within one session.
- `HELLO`: sequence0, no arguments. Accepted only disarmed, matching token, session nonzero. Repeating the same HELLO never rewinds sequence. Another owner cannot silently replace an existing session.
- Old token/session, duplicate or decreasing sequence are rejected/counted, never refresh watchdog. Rejection is not a latched SESSION_MISMATCH fault; timeouts still stop existing motion.
- A HELLO while armed causes OWNER_CONFLICT and stops. This is ownership discipline on a trusted ROS domain, NOT authenticated access control. Any publisher can request STOP or denial-of-service; isolate the network/domain.
- `RELEASE`: authenticated disarmed/inactive command, releases ownership and changes token. It never clears a fault, calibrates or arms. Owner must stop first. Otherwise recover ownership through deliberately inspected MCU reset/reconnection.

Wait for acknowledgements between commands. Keep-last1 can overwrite different commands sent back-to-back. Never run multiple command publishers. No command automatically clears a fault, arms, retries or resumes.

### Operations

| Operation | Arguments | Gate/behavior |
|---|---|---|
| HELLO | none | Sequence0; claim disarmed session |
| CLEAR | none | Explicit inspected fault acknowledgement; disabled, fresh sensors and stationary required |
| CAL | none | Disarmed, no fault, stationary rear wheels, valid fresh IMU;3s gyro calibration |
| ARM |0 or1 |0 records disarm edge;1 requires calibrated/fresh/stationary/fault-free state |
| ZERO | none | Required after ARM1; no movement |
| WHEELS |mode left right |mode0=forward DRIVE;mode1=equal/opposite TURN; radians/second |
| ANGLE |degrees | Local absolute heading from calibration zero, range-180..180 |
| KEEP | none | Refreshes only active bounded ANGLE action, never wheel-command freshness |
| CONFIG |Lkp Lki Lkd Lff Rkp Rki Rkd Rff | Atomic runtime linear tuning, disabled/not calibrating only |
| RELEASE | none | Release disarmed session |

All numeric arguments finite. CONFIG: Kp0..12, Ki0..5, Kd0..1, FF0..35. Calibration/configuration RAM-only. Limit/mode/fault changes are not runtime configurable. Invalid accepted-session commands stop/latch INVALID_COMMAND; invalid CONFIG values stop/latch INVALID_CONFIG. Malformed messages stop even without a valid envelope.

Sequence for a future explicitly authorized motion controller: HELLO, battery-off CAL, wait READY, ARM0, ARM1, ZERO, then WHEELS or ANGLE. ARM alone never drives. Ordinary motion needs repeated full WHEELS commands; KEEP cannot sustain stale wheel targets. ANGLE uses repeated KEEP plus its nonrenewable15s deadline.

A new mode or direction requires STOP, stationary settling and another explicit arm/zero handshake. Opposite signs under power fail closed. WHEELS bothzero immediately disarms; one zero wheel disables that side immediately. In DRIVE both targets nonnegative. TURN requires left+right≈0 within1e-6rad/s. Values above3rad/s are rejected, not silently clamped.

ANGLE uses1degree gyro tolerance, low angular rate and existing heading settling. This adapter additionally waits for both wheels/raw encoders stationary and300ms dwell, then disarms. Error outside tolerance after coasting faults; no reverse hunting. No2D waypoint tolerance is implemented here because ROS2 owns position goals. The standalone5cm estimated goal radius is not a universal firmware limit.

## Telemetry schemas

B1 (20 fields including prefix):

```
B1,time_ms,token,session,sequence,state,mode,fault,left_ticks,right_ticks,left_rad_s,right_rad_s,left_target,right_target,left_pwm,right_pwm,yaw_deg,rate_rad_s,heading_fresh,command_age_ms
```

I1 (14 fields):

```
I1,time_ms,sample_ms,sequence,valid,who_am_i,ax,ay,az,gx,gy,gz,temperature,errors
```

Acceleration m/s² includes gravity; gyro rawrad/s, temperatureC. Invalid/stale IMU values are explicitly nan with valid0. Counts and uint32 identifiers use exact integer formatting, not%.6g. Heading is gyro-only relative yaw, not absolute compass heading; roll/pitch quaternion fusion is not provided.

S1 (36 fields):

```
S1,time_ms,token,state,fault,calibrated,healthy,session,rejected,max_service_ms,max_sample_ms,reset_bits,first_fault,detail,previous_state,fault_ms,fault_session,fault_sequence,watchdog_ms,fault_left_target,fault_right_target,fault_left_ticks,fault_right_ticks,fault_left_speed,fault_right_speed,fault_left_pwm,fault_right_pwm,command_age_ms,sensor_age_ms,sample_interval_ms,ax,ay,az,gx,gy,gz
```

The tail after watchdog_ms describes the first-fault snapshot, not current motion. It includes applied outputs before disable. Preserve the first fault while latched; STOP never overwrites it. CLEAR retains the snapshot until a later incident replaces it. Snapshot IMU/speed numbers use float precision to fit RAM. reset_bits packs startup RSTSR0<<24 | RSTSR2<<16 | RSTSR1; SDK may already have processed some flags, so treat this as available raw status, not guaranteed exhaustive reset attribution.

State0BOOT,1SELF_TEST,2UNCALIBRATED,3CALIBRATING,4DISARMED,5ARMED_IDLE,6ACTIVE,7FAULT. Mode0NONE,1DRIVE,2TURN,3ANGLE. Fault names/order are defined in BaseSafety.h and tools/protocol.py.

## Host inspection (only after a separately authorized battery-off upload)

Start Agent in a separate terminal with the installed ROS environment:

```
source /opt/ros/jazzy/setup.bash
source ~/micro_ros/install/setup.bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0 -b 115200 -v4
```

Passive inspection:

```
source /opt/ros/jazzy/setup.bash
python3 ~/Arduino/AmrRosBase/tools/base_check.py
```

Explicit battery-off calibration:

```
python3 ~/Arduino/AmrRosBase/tools/base_check.py --calibrate --battery-disconnected
```

Inspected fault acknowledgement is separate:

```
python3 ~/Arduino/AmrRosBase/tools/base_check.py --clear-fault --battery-disconnected
```

ROS teleop helper is now provided: tools/teleop_bridge.py, with explicit operator arm and stale-input STOP. See TELEOP.md; no powered run was performed. Do not use older bench/heading/waypoint scripts: command protocols differ. Do not upload while motor battery is connected. The2026-12-12 explicitly authorized battery-off upload replaced waypoint firmware; any later upload resets calibration again.
