# AmrRosBase safety contract and commissioning gates

## Latest UART recovery validation

Project TX now bypasses the core unbounded Serial.write wait using bytewise SCI9 register polling with clock/poll/frame budgets. Fault26TRANSPORT_TX disables/latches; transport reopening never clears/rearms. Six native suites and9 Python tests passed; full-firmware forced-zero hardware tests passed ready/completion timeout injection and deliberate CPU hang/WDT reset/micro-ROS recovery. Normal142392byte firmware restored, calibrated, zero-teleop checked and60s stationary verified with max sensor interval46ms/I2Cerrors0/finalPWM0. See UART_FIX.md. This updates the earlier untested-full-firmware-watchdog statement below; external energized-output/reset-glitch/current protection remains unqualified. Original powered stall root cause and accelerometer norm discrepancy remain unproven/unfixed. Battery last confirmedDISCONNECTED; no powered retry performed.

## Status

Updated2026-12-12: explicit battery-off upload completed; AmrRosBase now installed. Live stationary calibration and ZERO-only operator-arm/input-loss STOP/MCU500ms timeout checks passed. No nonzero WHEELS/ANGLE command or powered motion was sent. The deliberately induced COMMAND_TIMEOUT was inspected and cleared; final state DISARMED/faultNONE/PWM0. Existing standalone waypoint sources/logs remain preserved, but that sketch is no longer installed. Its prior route success does not validate this integration. See TELEOP.md for current tooling/evidence; acceptance items below remain required where not yet demonstrated.

The earlier unexplained MCU/communication stall is NOT declared fixed. This integration adds an MCU hardware watchdog and more bounded servicing, but reset timing, pin behavior, false resets and recovery must be measured battery-off. A software watchdog cannot execute during a CPU hang. The hardware watchdog still has latency, depends on functioning hardware/clock/reset circuitry and does not replace independent motor-energy isolation.

## Implemented mechanisms

- Boot/self-test/calibration/disarmed/armed-idle/active/fault states; no automatic motion or arming.
- Explicit owner/session and monotonic sequence, zero-command handshake, stale/replayed command rejection.
-500ms command watchdog. Only complete WHEELS updates refresh wheel motion; KEEP is limited to an already-active bounded ANGLE.
-5s armed-idle permission window; DRIVE has no fixed total-duration cutoff while full fresh wheel commands continue. The500ms command watchdog and all sensor/encoder/control protections remain active. TURN/ANGLE retain a15s absolute deadline that no heartbeat can renew. Switching mode requires stop/rearm. ROS2 must enforce navigation progress/action policies; the supplied Nav2 fragment is NOT running or connected to this firmware.
-3s stationary gyro calibration, failed calibration latches a fault. Gyro bias only; it does not correct acceleration scale/bias.
-100ms IMU age/sample-gap acceptance inherited from AngleControl. Nonfinite, identity/I2C failure, invalid gravity/Z-up and timing checks prevent continued IMU-dependent motion. Sensor initialization/probing only disarmed.
-200ms wheel feedback/controller period. While armed, a control interval>300ms faults; a gap still cannot be noticed until code executes. Main-loop maximum service interval and maximum sensor sample interval are published.
-1s missing raw encoder edge while PWM applied; meaningful wrong-way displacement>=2counts/interval; impossible count changes using12rad/s+3count allowance; provisional8rad/s overspeed cutoff.
- Sustained wheel speed error>2rad/s for2s after a2s startup grace faults TRACKING_ERROR when PWM is applied. These bounds are initial commissioning choices, not calibrated mechanical ratings. No automatic stall retry.
- Stop/disconnect/rejected accepted-session command disables output and disarms. First cause/snapshot preserved through subsequent STOP requests.
- GPIO direction interlock, physical right-forward polarity retained, no immediate powered reversal. Target slew1.5rad/s², immediate zero-side disable, PI anti-windup, integrator reset on disable.
- Existing PWM bounds: forward20..35, turning45..60; stop0. These are not current limits or electrical safety qualifications. Forced minima can cause startup steps and overshoot.
- Hardware WDT requested2000ms using the installed core WDT library; actual selected timeout published. Feed only at end of main loop after safety/control work, never from ISR or transport. Setup failure inhibits arming. Recorded watchdog-reset flags latch WATCHDOG_RESET, requiring explicit acknowledgement/recalibration as needed. No automatic resume after reset.
- All micro-ROS teardown begins with outputs disabled. Executor allocator has static lifetime. Transport UART initialization idempotent; bytewise writes preserve the verified chunk-boundary workaround.

## Fault map

| Value | Fault | Behavior |
|---|---|---|
|0|NONE|No latched incident|
|1|COMMAND_TIMEOUT|Disable/rearm required|
|2|AGENT_LOST|Disable/reconnect disarmed|
|3|INVALID_COMMAND|Disable/latch|
|4|SESSION_MISMATCH|Reserved label; actual stale envelope handling rejects/counts without refreshing watchdog|
|5|OWNER_CONFLICT|HELLO while armed disables/latches|
|6|INVALID_CONFIG|Disable/latch, previous configuration retained|
|7|ENCODER_MISSING|Disable/latch, inspect drive and feedback|
|8|ENCODER_DIRECTION|Disable/latch, includes direction interlock detail10|
|9|ENCODER_JUMP|Disable/latch|
|10|OVERSPEED|Disable/latch at provisional8rad/s|
|11|TRACKING_ERROR|Disable/latch after bounded persistence|
|12|IMU_NOT_FOUND|Initialization/reinitialization failure after startup grace|
|13|IMU_ID|Unsupported nonzero WHO_AM_I|
|14|IMU_READ|Reserved separate read-error label; current active read failure is reported through IMU_STALE with I2C error counter|
|15|IMU_STALE|Invalidate active permission/calibration as appropriate|
|16|IMU_TIMING|Gyro sample interval/reset failure|
|17|IMU_MOUNT|Gravity/Z-up predicate failed; retained heading detail|
|18|CALIBRATION|Stationarity/count/variance failure|
|19|CONTROL_DEADLINE|Armed control update>300ms|
|20|ACTION_DEADLINE|Nonrenewable TURN/ANGLE action expired; not a DRIVE total-time limit|
|21|WATCHDOG_INIT|Cannot clear through host; reset/review required|
|22|INTERNAL|Cannot clear through host; reset/review required|
|23|WATCHDOG_RESET|Available startup reset flags indicated WDT/IWDT|
|24|HEADING_DIRECTION|Local ANGLE moved wrong way|
|25|HEADING_OVERSHOOT|Local ANGLE exceeded1degree tolerance|
|26|TRANSPORT_TX|Bounded TX failed; detail identifies timeout/poll/frame/disabled error; disable/latch|

Heading detail values retain AngleControl::Heading::Error. Original mount snapshot remains in heading.mountFault; status first-fault records include raw acceleration/gyro and detail. No pressure/current/temperature inference is fabricated from encoder/IMU data.

Fault clearing never arms. Host must explicitly CLEAR only after inspecting cause; firmware requires stopped wheels and fresh usable raw sensors. Hardware/internal initialization faults cannot be bypassed by CLEAR. Invalid calibration requires CAL after fault clearance. Stationary recognition uses speeds, recent raw encoder movement and gyro rate, not filtered speed alone.

## Stop semantics

Normal local angle success requires estimated heading within1degree, low angular rate, wheel/raw-edge stationary checks and additional300ms dwell. It then disarms. Coasting beyond heading tolerance faults rather than hunts/reverses. Ordinary wheel-command completion is owned by the ROS controller; zero-zero WHEELS or unconditional STOP disarms immediately. The firmware does NOT claim success at a ROS waypoint merely because motors are disabled.

All present stops disable/coast. There is no certified braking function, measured stopping-distance envelope or safety-rated E-stop implementation. Loss of drive can still permit rolling, slope motion and spin-down. A stuck-on bridge or welded contactor cannot be diagnosed reliably by PWM state alone.

## Not implemented / requires hardware or separate work

- Voltage/current/temperature/driver-fault/E-stop input sensing: no such verified sensors are wired. No undervoltage, overcurrent, thermal or physical E-stop monitoring claim. Install appropriately rated fuse/BMS/wiring, isolation hardware and sensors before implementing these faults.
- No safe-torque-off, independent hardware enable watchdog or certified functional-safety channel.
- No closed-loop current limit, measured stall current cutoff or automatic jam recovery.
- No guaranteed uncommanded-motion classification: coasting/manual movement cannot be distinguished from an electrical fault using current wiring. Encoder overspeed and direction checks are not a complete runaway detector.
- No obstacle/bump detection, map/localization, acceleration-independent tilt estimation, absolute yaw or magnetometer correction.
- No six-pose accelerometer calibration. Earlier stationary norm~1.114g remains unresolved;1.5g upper acceptance was an operator-selected protection relaxation, not a sensor fix. Z-up ratio0.94 and lower0.8g remain inherited.
- No validated50Hz wheel PID, loaded gain tuning, measured stopping tolerance, arbitrary reversing translation or production ros2_control interface.
- No persisted configuration/mission state, flash fault history, authenticated commands or guaranteed unique boot UUID. Logs and session IDs are diagnostics/ownership safeguards, not security credentials.
- No full waypoint/nav ROS2 node or odometry adapter for B1 yet. Existing old-topic odometry must not be assumed compatible. tools/teleop_bridge.py now provides explicit-arm Twist commissioning control, but requires stop/settle/rearm on mode/direction changes and is not a seamless Nav2 adapter.

## Required acceptance before powering motors

1. Compile and run native/protocol tests; preserve build output and source version.
2. Confirm motor battery physically disconnected and one serial owner; close old Agent/Serial Monitor before upload.
3. Upload ONLY with fresh user authorization; installed waypoint sketch/RAM calibration will be replaced.
4. Verify boot/reset/reconnect outputs zero. Verify all PWM/enables physically, not telemetry alone.
5. Run Agent, confirm B1/I1/S1 schemas, identity0x70 and exact counters; inspect requested/actual WDT period and raw reset status.
6. Run explicit stationary calibration, inspect baseline acceleration and drift. Stop if mount/scale/timing check fails; do not raise thresholds to force success.
7. Battery-off ARM/ZERO and command-loss tests: no old command/session/reconnect may rearm. Verify500ms timeout with independent timing measurement.
8. Battery-off fault injection: missing I2C, stale/invalid/NaN/oversized commands, wrong session/sequence, mode/reversal rejection, encoder jump/direction and TURN/ANGLE deadlines. Verify DRIVE can continue beyond20s only while fresh valid wheel commands arrive, then stops at500ms command loss. Host progress checking is separate and must be integrated/tested before navigation.
9. Battery-off deliberately stalled-loop test with an independently reviewed diagnostic build. Measure actual watchdog reset latency and all motor pins during reset. Do not perform on this source through a remotely accessible hang command; none exists.
10. Reconnect cycles and long-duration stationary telemetry under host load. Confirm no uncontrolled reset loops, memory exhaustion or unexplained silence. Native mock allocation success is not middleware RAM proof.
11. Only after these pass and independent disconnect/protection readiness: separately authorized secured wheels-raised one-side pulses, then both sides. Stop on faults; no blind automatic retry or fault acknowledgement.
12. Small supervised ground turns/translations with independent angle/distance measurements before any mission. Keep logged estimated and independently measured results distinct.

This new firmware does not make the previously unexplained stall safe by declaration. If any operation hangs, watchdog reset and physical enable behavior must be demonstrated before powered operation.
