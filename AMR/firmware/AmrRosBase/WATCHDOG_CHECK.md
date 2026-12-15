# Battery-off watchdog verification2026-12-12

## Latest follow-up: sensor recovered, software/reconnect checks passed

Operator power-cycled USB; raw IMU recovered (0x70, valid1, I2Cerrors0). Stationary calibration passed. Three passive Agent restarts kept all targets/PWM0, renewed session tokens and did not reset MCU. Reconnection exposed a161ms sensor gap during entity creation; IMU_TIMING latched and invalidated calibration rather than allowing stale-heading reuse. Evidence results/passive-reconnect-20261212-123836.json. That inspected gap fault was separately cleared while battery-off, then stationary CAL passed after Agent stabilized.

A60s stationary capture then passed:1120unique samples, invalid0/I2Cerrors0, final DISARMED/faultNONE/calibrated/fresh/targetsPWM0. Acceleration norm remains1.11686g; no calibration fix claimed. Evidence results/imu-stationary-20261212-124028.json. Lifetime max sample gap481ms includes earlier reconnection; do not present it as an armed-run timing result. No unexplained reset/communication loss occurred during this stationary window.

Repeated restored-firmware live ZERO teleop test passed: arming handshake, stale Twist stop and paused-bridge MCU500ms timeout, targets/PWM0. Evidence results/live-teleop-zero-20261212-124105.json. The deliberately induced timeout was inspected/cleared; final healthy/calibrated/disarmed. Opened read-only encoder/IMU displays, teleop bridge and keyboard terminal; bridge HELLO only, sequence0, no motion command. Physical motor battery last confirmedDISCONNECTED. All underlying diagnostic limitations below remain: no external electrical reset-glitch/energized-enable/driver qualification, no claim that the original intermittent stall is fixed. Only a separately authorized secured wheels-raised supervised powered commissioning step may be considered; not autonomous/floor operation.

Historical initial restoration blocker below was resolved by power cycle; it remains evidence of a sensor/bus reset vulnerability, not an issue silently bypassed.

User authorized battery-off checks before a possible later powered test. Teleop bridge was gracefully stopped/released and Agent stopped. Uploaded temporary standalone AmrWatchdogCheck; no nonzero PWM or driver-enable command exists in that sketch. It accepts an explicit RUN_WDT_ZERO command, starts core WDT with requested2000ms, reports the actual selected2796ms and deliberately freezes the main loop without feeding it.

## Result

Host saw WDT_HANG_BEGIN,2796,1 then WDT_BOOT,2,0,0,0,0,0,0,0 after3.30868seconds. Reset status2 is the WDT reset flag. Both enable pinsD7/D8 and PWM pinsD6/D9/D10/D11 read LOW after setup following reset. Evidence: results/watchdog-hang-zero-20261212-123407.json. Pins were also LOW BEFORE the hang; no energized-enable transition was tested.

The first diagnostic used .noinit SRAM to correlate resets; its marker did not survive this board's boot path, so it could not return its expected pass frame despite receiving a WDT reset flag2. That was an inconclusive test harness, not proof that WDT failed. Replaced it with host-side correlation between the explicit hang marker and subsequent hardware reset flag/boot record. Retained no deliberate hang command in production AmrRosBase.

## Limitations

-2796ms is selected WDT timeout;3.30868s includes serial/boot reporting latency, not a precisely instrumented motor shutdown latency.
- Pin evidence is MCU digitalRead AFTER setup configured LOW. It is NOT independent oscilloscope/meter evidence of reset-transition pin voltages, absence of brief glitches or driver behavior.
- No test of enableHIGH becomingLOW at reset; enables stayedLOW throughout.
- No physical loaded bridge, stuck-on transistor, braking, current protection or hardware E-stop qualification.
- Main-loop hang exercised a minimal diagnostic using the same core WDT, not every possible failure inside full micro-ROS firmware.
- Earlier intermittent firmware/communication stall remains unexplained.

## Restored firmware and NEW blocker

Restored AmrRosBase by compiling/uploading142120flash/23216globals, Agent restarted (/tmp/amr-ros-base-agent-restored.log). Board now runs AmrRosBase, NOT diagnostic. No teleop bridge was restarted, no CAL/CLEAR/ARM/WHEELS/ANGLE command was sent after restoration.

Live restoration check FAILED sensor readiness: IMU_NOT_FOUND fault12, IMUvalid0, WHO_AM_I0, sample_sequence0 and growing I2C error counter. Fault began at uptime3002ms. Agent/feedback/status are alive; final motor stateFAULT, both targets/PWM0, wheel speeds/ticks0. Evidence: results/post-watchdog-restore-20261212-123537.json. Earlier successful IMU/calibration records are historical, not current readiness. Cause could include sensor/bus power/reset/wiring behavior; no cause is asserted without evidence. Do NOT raise thresholds or clear/bypass an absent sensor.

Physical testing is BLOCKED. Keep motor battery disconnected. Next operator step: deliberate USB/IMU power cycle with no other power/backfeed, then fresh communication/sensor checks; inspect wiring only power-off. Need verify IMU recovery and recalibrate. Remaining reconnect/long-duration checks and independent motor-enable reset verification are still pending. No automatic powered test or repeated drive attempt occurred.
