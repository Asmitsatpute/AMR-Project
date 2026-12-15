# Bounded UART TX fix and full-firmware battery-off validation2026-12-12

## Current installed state

User explicitly confirmed motor batteryDISCONNECTED and requested both the fix and battery-off UART/watchdog recovery task. New NORMAL AmrRosBase compiled/uploaded142392bytes flash/23216globals. Generated forced-zero diagnostic firmware was used temporarily, then removed by restoring the normal sketch. Normal firmware does NOT recognize DIAG_* commands. Final calibration passed; intentional zero-test COMMAND_TIMEOUT inspected/cleared. Final telemetry DISARMED/faultNONE/calibrated/fresh/targetsPWM0, I2Cerrors0. Agent running at /tmp/amr-bounded-tx-production-agent.log. Teleop controls remain stopped; read-only displays can be restarted safely. No powered movement or nonzero WHEELS/ANGLE request in hardware diagnostics.

## What changed

The installed core UART::write waited indefinitely for a TX interrupt callback and ignored the FSP write return code. The fix does NOT patch the installed Arduino core, installed libraries or middleware globally. It replaces ONLY the project's custom transport transmit path:

- BoundedTx.h: host-testable byte transmitter. Every wait has1ms clock deadline plus4096-poll limit, so a frozen micros/SysTick cannot cause an infinite wait. A frame has200ms budget. Completion count includes only bytes whose last bit completed; never silently retries a partially transmitted byte.
- UnoR4PolledTx.h: UNO R4 WiFi -DNO_USB/SCI9 (P109/P110, SerialUART1) adapter. Serial.begin remains idempotent for baud/pin/RX setup; RX interrupts and Serial.available/read remain unchanged. TX uses hardware TDRE/TEND polling, not FSP TX or its IRQ callbacks. Disable TIE/TEIE; preserve RE/RIE. No other SCI9 TX owner or Serial.write/flush/write_raw may be used concurrently. Compile guards reject other board/USB mappings.
- usbWrite retains bytewise transmission, waits for full TEND (not just data-buffer-empty), services sensor/control between groups of8completed bytes and NEVER feeds WDT from transport. It does not switch back to the previously faulty bulk-write path.
- On failure: disable TX, latch TxError, call the local first-fault/motor-disable path, return completed length/error. Future writes fail immediately until a new logical transport is opened. Opening transport may restore communication, but NEVER clears the motor fault, calibration gate or arming state.
- New fault26TRANSPORT_TX; telemetry schema lengths unchanged. Detail1invalid buffer,2TX disabled,3ready timeout,4completion timeout,5frame timeout,6finite poll guard,7already latched transport.

This fixes a demonstrated source robustness defect. It does NOT establish that this exact wait caused the original powered incident, nor exclude motor EMI, power/ground problems, CPU/interrupt faults or other firmware failures. Earlier stall report remains in STALL_INVESTIGATION.md.

## Offline proof

Six native suites passed with UBSan/ASan as applicable, plus9 Python tests. Coverage includes exact513-byte stream/chunk endings, no FSP-TX callback dependency, ready/complete stuck flags, frozen clock, disabled transmitter, wraparound, whole-frame budget/null bounds, fault latching, no automatic rearm and normal-build rejection of DIAG_HANG.

The full-sketch native test confirms TX error disables/latches TRANSPORT_TX, further writes fail closed, and reopening transport does not clear/rearm. The diagnostic variant test requests maximum outputs across all modes and verifies compile-time isolation keeps enables/PWMLOW.

## Full-firmware hardware fault injection, battery disconnected

Generated /tmp/amr-diagnostics/AmrRosBaseZero from EXACT production .ino/headers using tools/make_zero_diagnostics.py. Its source-manifest.json records SHA256 hashes. The only compile flag AMR_ZERO_OUTPUT_DIAGNOSTICS enables guarded DIAG_* hooks and unconditionally forces output applicationLOW. No diagnostic is run automatically at boot. Diagnostic build142464flash/23216globals.

Ran tests/live_tx_recovery.py --battery-disconnected against the real board/full micro-ROS Agent. No ARM/WHEELS/ANGLE command was sent.

Evidence: results/tx-recovery-20261212-135914.json:

1. DIAG_TX_READY: forced TX-ready predicate stuck. TRANSPORT_TX/detail3 reported, disarmed/PWM0, telemetry returned in0.937s.
2. DIAG_TX_COMPLETE: forced TX-completion predicate stuck. TRANSPORT_TX/detail4 reported, disarmed/PWM0, telemetry returned in0.943s.
3. DIAG_HANG: deliberately froze command callback/main loop in full firmware. Hardware watchdog reset and micro-ROS connection recovered, new token/session0, WATCHDOG_RESET23 latched, reset_bits6 containing WDTRF2, targetsPWM0. Telemetry returned4.145s after request.

The~0.94s figures include ROS publication/reconnection/status latency; they are NOT local1ms timeout measurements. Native fake-clock tests establish wait deadlines. The4.145s figure includes command delivery, watchdog and full ROS reinitialization; selected hardware WDT remains2796ms. No external oscilloscope measurement of energized driver shutoff/reset glitches was made. Fault injection simulates ready/complete flag failure, not motor interference itself.

Explicit CLEAR acknowledged ONLY the known deliberately injected TX errors between tests. Watchdog reset then discarded ownership; there was no automatic fault-clear/arm/motion. Normal firmware was recompiled/uploaded after this test, removing all DIAG_* entry points; it started UNCALIBRATED/faultNONE as expected after upload reset.

## Restored normal firmware validation

- Battery-off CAL passed: results/check-20261212-140044.json.
- Real MCU zero-only teleop test passed: results/live-teleop-zero-20261212-140044.json. Handshake, stale Twist disarm and paused bridge MCU COMMAND_TIMEOUT; no motion requests, all targets/PWM0.
- Expected timeout separately inspected/cleared: results/check-20261212-140051.json.
-60s stationary capture: results/imu-stationary-20261212-140151.json.1079unique IMU samples, invalid0, I2Cerrors0; maximum observed lifetime sensor interval46ms, service interval32ms. Final DISARMED/faultNONE/calibrated/fresh/targetsPWM/speeds/ticks0.
- Acceleration norm remains1.11570g. The sensor bias/scale issue is NOT fixed, normalized or hidden. Existing1.5g predicate and all sensor/motion protections unchanged.

## Reproduction and next gate

```
bash ~/Arduino/AmrRosBase/tests/run_tests.sh
python3 ~/Arduino/AmrRosBase/tools/make_zero_diagnostics.py --output /tmp/amr-diagnostics/AmrRosBaseZero
```

The generator does not upload or open serial. A diagnostic upload/fault injection requires fresh confirmed motor-battery disconnection, no other serial owner, independent output isolation and explicit authorization. Always restore NORMAL firmware afterward; never attempt driving with the forced-zero build. Current installed sketch is NORMAL AmrRosBase.

Requested battery-off UART fault diagnostics and full-firmware watchdog/recovery testing are now complete. They are not approval for automatic powered retry or floor navigation. Any subsequent powered step needs separate explicit authorization, secured raised wheels, clear workspace and immediate independent physical power disconnect. Stop immediately on lost telemetry. Independently inspect electrical grounding/supplies/motor suppression before attributing every symptom to software.
