# Sticky keyboard teleoperation

## Installed software

The explicit ROS entry point `teleop_keyboard_sticky` adds latched key input to the existing focus-aware Qt window. The original `teleop_keyboard` entry point still uses hold-to-drive/key-release STOP.

```bash
source ~/AMR/env.bash
export ROS_DOMAIN_ID=0
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 run amr_base_ros teleop_keyboard_sticky
```

Run only one keyboard command publisher at a time. With SSH/X11, run the GUI through an authenticated X11-forwarded connection; do not bypass X authentication or use `xhost +`.

## Controls

- Click ARM, remain neutral and wait for ARMED_IDLE. Begin within the existing firmware five-second permission window.
- Tap I/Up: forward, requested 0.10 m/s.
- Tap J/Left or L/Right: in-place turn, requested +/-0.30 rad/s.
- Tap U/O: forward arc, subject to existing feasibility/wheel limits.
- Releasing the movement key does NOT stop in sticky mode. The window continues publishing the selected Twist at 20 Hz while armed and focused.
- K, Space, Escape, STOP, focus loss, window close, bridge rejection/disarm or firmware fault stops/disarms. Outputs coast; they are not a brake.
- Tapping a different motion key stops rather than switching direction under power. Explicitly rearm for a new segment; no automatic rearm or fault recovery.
- Reverse remains unsupported. No firmware watchdog, PWM limit, sensor gate or encoder fault threshold was relaxed.

The bridge's 300 ms stale-input protection and firmware's 500 ms stale-command watchdog remain. These detect publisher/bridge failure, not an operator walking away while the focused window continues publishing. Never leave sticky motion unattended; keep independent motor-power isolation immediately available. The graphical window and software STOP are not safety-rated emergency controls.

## Current hardware blocker

The installed MCU firmware retains ENCODER_MISSING (7) from a turn with left target -0.975 rad/s, left PWM46 and no left encoder edges for one second. The right side reported movement. Robot turning alone does not show whether the left wheel moved.

A later manual left-wheel check changed BOTH encoder counters. Left counts covered2..62 and right74..132, so that test does not isolate a left encoder problem. Moving both wheels/chassis, mechanical coupling or electrical crosstalk must be distinguished by a one-wheel-at-a-time observation. Do not force a resistant gearbox.

The bridge is stopped and the fault has not been cleared. A sticky GUI does not authorize fault clearing, upload, or powered retry. Keep motor battery disconnected during investigation. The requested PWM25..40 linear /50..65 angular source revision compiled, but is NOT uploaded and does not fix this fault.

## Verification

Offscreen GUI tests use fake publishers and no ROS initialization or hardware. They cover preserved hold mode, startup zero/no automatic ARM, explicit ARM handshake, sticky persistence across release, repeated same key, different-key STOP, K/Space/Escape STOP, focus-loss STOP, fault/rejection STOP and close STOP. Native firmware suites and nine Python tests also pass; ROS package builds and tests pass. This is software verification, not continuous powered-drive qualification.
