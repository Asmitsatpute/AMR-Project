# Redgear Pro gamepad commissioning

## Detected hardware

Jetson read-only inspection found a Redgear receiver, USB 045e:028e, serial 3E529650, using the kernel xpad driver. It advertises a Microsoft X-Box 360 pad interface with 8 axes and 11 buttons:

- Stable joystick path: /dev/input/by-id/usb-D_Redgear_3E529650-joystick.
- Left stick: axis 0 horizontal (left negative), axis 1 vertical (forward negative).
- A: button 0; B: button 1; LB: button 4.
- Kernel axis codes: 0, 1, 2, 3, 4, 5, 16, 17.
- Kernel button codes: 304, 305, 307, 308, 310, 311, 314, 315, 316, 317, 318.

These are the enumerated XInput mappings, not yet an operator-verified physical mapping or proof of an active radio link. The package checks the device name and complete layout, never silently selecting a different controller.

The existing ROS joy package uses SDL/evdev. Its enumeration found no readable gamepads: nvidia can read /dev/input/js0 but not /dev/input/event5. This narrow reader uses the Linux joystick interface, opened read-only. No new driver, root access, udev rule or broad input-group membership is needed. It does not read keyboard events or touch robot serial.

## Read-only mapping check

```bash
source ~/AMR/env.bash
ros2 launch amr_gamepad_teleop inspect.launch.py
```

This launches only a gamepad monitor. It has NO cmd_vel, arm or stop publishers and does not start an Agent or bridge. Its topics are /amr/gamepad/joy and /amr/gamepad/status.

Move the left stick and return it to center; press/release A, B and LB individually. Verify the exact axis signs and button indexes above in the printed arrays. Turn off TURBO and any BACK+left-stick D-pad/stick swap. Stay in XInput mode; changing mode changes the interface and requires a fresh check. Power off the handset and unplug the dongle separately to observe the distinction between missing radio input and USB disconnect.

A receiver enumerating as a joystick is not proof that the handset is paired. JS_EVENT_INIT is cached kernel state and never counts as fresh physical input. A live event counter must increase when the relevant physical controls change. Other sticks/triggers cannot refresh movement permission.

Optional finite monitor:

```bash
ros2 launch amr_gamepad_teleop inspect.launch.py duration:=10.0
```

## Safety and commissioning limits

No powered test, Agent startup, robot serial opening, calibration, fault clearing, upload or movement is performed during package installation/testing.

The earlier powered stall's original cause is still unproven. External driver shutdown, energized-enable/reset behavior and physical stopping remain unqualified; accelerometer bias/scale is unresolved. Software tests do not certify safe operation. Independent physical motor-power disconnect remains essential. Disabling outputs is COAST, not a brake.

Before any initial live battery-off integration test, obtain fresh confirmation that motor battery is disconnected. Powered tests require separate explicit approval, chassis secured with wheels raised, a clear area and an operator at the physical disconnect. Stop if telemetry disappears; do not blindly rearm.

## Joystick timestamp alignment

An operator input check exposed a Linux joydev clock offset: on this Jetson, event timestamps are about 300 seconds behind CLOCK_MONOTONIC because they use the kernel jiffies epoch. The reader now aligns the clocks once from fresh-open kernel-generated initialization timestamps; initialization still never counts as a live handset event. It never reanchors from live input or after kernel reinitialization. A bounded 8 ms kernel-tick quantization allowance prevents false future-event rejection; the 250 ms stale-input limit is unchanged. A regression using the measured offset failed before the fix and passed afterward. Linux reference: https://github.com/torvalds/linux/blob/v6.8/drivers/input/joydev.c

## Deliberate wireless fail-closed behavior

The dongle can remain present when the handset is off or its radio link is lost. Repeating a cached Joy message would hide this. This adapter never treats ROS autorepeat or kernel initialization as a physical heartbeat.

Active motion requires a relevant, actual joystick event less than 250 ms old. The output stops/disarms on expiry. Therefore a perfectly steady held stick can also time out, even with a healthy radio link. This conservative commissioning limitation is intentional: short stick jogs/continuous small live stick changes may be needed, and every stop needs a new explicit arm. Do not relax the timeout or enable cached-input autorepeat to make long holds work.

Handset/dongle behavior still needs physical verification; a receiver that fabricates fresh changing input after handset loss is not qualified by these software gates. This is not a safety-rated wireless deadman. Use a controller/transport with independently observable link health or a qualified physical enable for production continuous driving.

## Operator controls, after separately authorized integration

1. Stop the read-only monitor before using teleop.
2. Only one firmware command owner may run. Do not run a keyboard bridge or another joystick adapter simultaneously.
3. A separately authorized Agent must already be running on the correctly identified Arduino port. This package never starts an Agent.
4. Launch only after the read-only physical mapping is confirmed:

```bash
source ~/AMR/env.bash
ros2 launch amr_gamepad_teleop teleop.launch.py mapping_verified:=true
```

The explicit launch starts the gamepad adapter plus the unchanged amr_base_ros teleop_bridge. It claims an idle firmware session but never arms automatically. Firmware must already be stationary, calibrated, healthy and fault-free. Fault recovery/calibration remain separately gated battery-off tasks.

5. Move and center the stick, releasing LB/A/B to establish a live neutral/released baseline. Wait for local READY and the bridge's IDLE session-owned message.
6. Hold LB, tap A at neutral. The adapter sends distinct arm=false then arm=true messages; remain neutral while the bridge completes its existing ARM0/ARM1/ZERO handshake.
7. Wait for ARMED_IDLE, release A, then provide NEW stick input while holding LB. Start within the local 4 s idle deadline (firmware's existing 5 s expiry is unchanged).
8. Left stick forward requests up to 0.10 m/s; left/right requests up to 0.30 rad/s. Reverse translation and infeasible arcs are rejected. Existing canonical kinematics enforce wheel limits; no firmware/control gains are changed.
9. B, LB release, centering after motion, stale physical input, device loss, invalid data, mode/direction change or bridge disarm/restart stops and locks the adapter. Release LB/A/B, center, and explicitly rearm for each new segment. Holding A/LB cannot automatically rearm.

Commands use dedicated /amr/gamepad/cmd_vel, /arm, /stop and /bridge_status topics, remapped into the existing bridge. They do not share the keyboard's /cmd_vel input. Bridge and firmware still enforce session ownership, fresh zero during arming, 300 ms host input timeout, 500 ms MCU command watchdog, no automatic fault recovery, and explicit rearm after motion stops.

The joystick reader and mapper run in the same process: if reading hangs, command publications also stop, allowing the existing bridge watchdog to act. If the mapper exits, launch shuts down the bridge; if the bridge exits, launch shuts down the mapper. A USB/device error is terminal until restart; no automatic reconnect/resume. Queued/stale events and kernel state reinitialization/overflow are rejected.

## Existing bridge CLI compatibility

ROS launch supplies --ros-args/remapping flags. The original bridge argparse rejected these. Only the remote canonical tools/teleop_bridge.py application-argument parsing was adapted to use rclpy.utilities.remove_ros_args; sys.argv remains intact for rclpy.init to apply the remappings. No firmware or bridge safety/kinematic behavior changed, and the laptop source was not altered.

The original bridge is preserved in ~/AMR/backups/teleop_bridge.before-gamepad-ros-args.py. The regression failed before this change and passes afterward without reaching ROS initialization. Both direct CLI and launch/remapping forms are tested. results/setup/source-sha256.txt remains the original transfer manifest; source-sha256-current.txt records the one intentional tool change. results/setup/amr-gamepad-bridge-ros-args.patch records the exact diff.

## Build and offline verification

```bash
source ~/AMR/env.bash
cd ~/AMR/ros2_ws
colcon build --packages-up-to amr_gamepad_teleop
colcon test --packages-select amr_base_ros amr_gamepad_teleop
colcon test-result --verbose
```

Policy tests use the already installed canonical teleop_policy.py, not copied/reimplemented kinematics. Tests cover explicit arming, startup held controls, deadman/STOP/centering, stale input/process pauses, direction/mode changes, invalid data, deadlines, queued events, timestamp wrap, disconnect, kernel reinitialization and the launch confirmation gate. No test drives the robot. An isolated-domain eight-second real-device monitor check also verified that the monitor exposes no robot-command publishers; only cached initialization was observed, with zero live control events. This is not a physical button-mapping or radio-loss validation.

## Sources

- Redgear Pro Series manual (XInput/DirectInput, pairing, mode switch, TURBO and stick swap): https://images-eu.ssl-images-amazon.com/images/I/81-ZT2lO1eS.pdf
- ROS Jazzy joy documentation (SDL/evdev and cached-state autorepeat): https://docs.ros.org/en/jazzy/p/joy/
- Actual USB identity, kernel driver, joystick layout and permissions were inspected on the Jetson, rather than inferred from web claims.
