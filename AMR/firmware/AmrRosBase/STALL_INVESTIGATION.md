# Powered forward-start telemetry loss: read-only investigation2026-12-12

## Safety/current state

No motion, rearming, upload, fault-clear, board reset or debug halt was issued by this investigation. Last explicit battery confirmation was CONNECTED; disconnection has been requested but not confirmed. Keep motor battery disconnected. Closed teleop controls after loss; STOP was published but not acknowledged at the time of failure.

USB was subsequently disconnected/reconnected (kernel reconnect13:45:32); current passive telemetry is alive after reboot, stateUNCALIBRATED/faultNONE/session0/targetsPWM0, IMUvalid1/errors0, startup reset_bits0. This new boot does NOT reveal the prior stall cause or prove the original STOP/WDT behavior. Do not recalibrate/rearm merely to reproduce under power.

## Recorded sequence

Source evidence: results/teleop-20261212-125219.json.

- Left TURN: targets-0.975/+0.975rad/s, PWM45..46; gyro yaw progressed~2.39 to91.64deg. Key-release STOP was acknowledged DISARMED/PWM0. Rear wheel response strongly unequal; no calibrated speed/angle claim.
- Later forward start: WHEELS0 2 2 (0.1m/s request); last feedbacktime847929ms, sequence123, stateACTIVE/modeDRIVE/faultNONE, targets2/2rad/s, PWM20/20, speeds0, rear counts-132/107. IMU was fresh and rate0.00115rad/s.
- Host continued publishing fresh WHEELS sequence124..126 after last feedback. No stale-command timeout initiated the observed loss.
- Bridge detected telemetry age>400ms and sent STOP at monotonic9561.6076. No output-disable acknowledgement arrived. All B1/I1/S1 streams disappeared together, while GUI/bridge processes and Agent were alive.
- No current/voltage/temperature or CPU program-counter evidence exists at the instant of failure.

Host event times are monotonic; do NOT convert them with today's wall/monotonic offset because sleep/clock adjustment changes that relationship. Anchoring near saved log write gives approximate failure12:51:22; kernel logged Arduino USB disappearance12:52:41, later than initial telemetry loss. Therefore that later disconnect is not proof of the original cause. USB returned13:45:32; currently receiving a fresh uncalibrated boot.

## Findings with confidence

### Confirmed: this is not simply low commanded speed or the GUI's key-release stop

Fresh forward commands existed during loss. A motor that remains still should trigger existing missing-encoder logic after1s and publish a fault. An ordinary IMU/mount error also leaves fault/status publishing alive. Neither alone explains all telemetry disappearing without an acknowledged fault. Teleop input staleness was handled by sending STOP, but transport delivery/MCU execution were not confirmed.

### Confirmed source weakness: UART transmit contains an unbounded internal wait

Installed core1.6.0 `cores/arduino/Serial.cpp`, UART::write(uint8_t), approximatelylines113..123:

```
tx_empty = false;
tx_complete = false;
R_SCI_UART_Write(&uart_ctrl, &c, 1);
while (!tx_empty) {}
```

R_SCI_UART_Write return status is ignored. tx_empty is set by the UART_EVENT_TX_DATA_EMPTY callback and is volatile. If a write fails or completion interrupt/callback is lost, this call can spin indefinitely. The project's usbWrite calls this function bytewise; any timeout around usbWrite cannot interrupt a blocked inner call. Main-loop500ms command and100ms sensor checks cannot run while blocked. Bytewise transport remains necessary for the earlier proven bulk-write corruption; restoring bulk writes is NOT a justified fix.

This is a real robustness gap, NOT proof that the MCU was stopped here. The hardware watchdog should normally recover a spinning CPU; missing telemetry afterward does not distinguish no reset, reboot/transport recovery failure or an electrical disturbance affecting the ESP32 USB/UART bridge.

### Confirmed limit of watchdog evidence

The previous watchdog proof deliberately froze a minimal sketch with outputs alreadyLOW. It demonstrated a WDT reset and steady post-setup LOW pin readback, not full micro-ROS recovery or a powered driver shutdown. The selected timeout2796ms is not a guarantee of observed physical stopping latency.

The core WDT convenience initializer also sets stop_control=WDT_STOP_CONTROL_ENABLE; its API says counting stops in sleep. No sleep call was found in the core UART transmit hot path, so this is NOT established as the cause. Review sleep/interrupt/clock behavior in a full diagnostic before claiming watchdog coverage.

## Evidence-ranked hypotheses

1. **Transport/UART/USB-bridge or electrical disturbance at motor startup.** Timing association and simultaneous topic loss support this class. Motor EMI, ground bounce or supply sag could disturb MCU, ESP32 bridge or UART. A battery that works normally does not establish clean logic rails or grounding. No voltage trace exists, so do not call brownout proven.
2. **Firmware block, hard fault, stack/heap corruption or interrupt starvation.** Unbounded UART wait is an identified candidate. Full firmware memory/interrupt behavior was not captured; native tests/minimal WDT tests cannot exclude this. The UNO core's stack reservation and nested formatting/middleware calls deserve measurement, not unsupported claims of overflow.
3. **Ordinary missing encoder, IMU threshold or command watchdog fault alone.** Lower explanatory value: these should disable and continue publishing fault telemetry. Do not increase PWM or raise IMU thresholds to fix a communication-wide loss.

## Next discriminating tests, battery-OFF first

1. Obtain explicit battery-disconnected confirmation. Keep controls stopped.
2. Add reviewed bounded UART error handling/diagnostics without removing bytewise transport or changing installed core globally. Validate actual UART errors and callback timeout paths, not only outer-loop timers.
3. Add main-loop phase/high-water diagnostics and an independent heartbeat pin; measure stack/heap headroom and startup/reset causes. Preserve fault evidence before reboot, using debug capture or reliable storage; the .noinit marker already proved unreliable across this board's boot path.
4. Reproduce communication faults WITHOUT motors energized; capture SWD PC/backtrace during a real stall. Debug halting must never occur while motor power is connected.
5. Validate full firmware watchdog reset/reconnection with explicit motor-output isolation and pin monitoring, not only the minimal sketch. Include stuck UART callback/ISR and interrupted I2C cases.
6. Inspect motor-current return routing, common logic ground, supply decoupling, motor suppression, USB cable/port and verified driver wiring. Never send motor current through Arduino ground jumpers/breadboard paths. Measure5V/3.3V and UART TX/RX with suitable equipment before any separately authorized powered reproduction.
7. Any later motor test must be independently supervised, physically secured and power-isolated immediately on missing telemetry. No repeated unchanged powered attempts.

No single root cause is proven yet. The exact blocker is missing CPU/transport/electrical evidence at the moment of failure. A later recovered boot cannot supply that evidence retroactively.
