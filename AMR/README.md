# AMR NVIDIA workspace

## Scope and safety

This workspace contains the current laptop AmrRosBase sources, project-local Arduino libraries, historical evidence, ROS 2 packaging and a native micro-ROS Agent build workspace.

Setup does not authorize hardware operation. The last handoff battery report was CONNECTED; the current physical state is unknown. Do not upload firmware, open robot serial, start the Agent, calibrate, clear faults, arm or send motion without separate authorization. Fresh motor-battery-disconnected confirmation is required before uploads and hardware fault diagnostics.

No robot startup service, automatic arming, shell startup modification or serial permission change was installed. Provider credentials and host build artifacts were not transferred. Firmware behavior is unchanged. Read firmware/AmrRosBase/{README,SAFETY,TELEOP,UART_FIX,STALL_INVESTIGATION}.md; older battery and installed-state statements in these copied historical documents are superseded by the handoff and this note.

## Environment

- Ubuntu 24.04.4 LTS, aarch64; NVIDIA L4T 39.2.1. JetPack metapackage was not installed.
- Existing ROS 2 Jazzy Desktop: /opt/ros/jazzy. Reused without upgrades.
- Arduino CLI 1.6.0 (commit 50a0e80da), official Linux ARM64 archive, SHA-256 verified.
- Board core: arduino:renesas_uno 1.6.0.
- FQBN: arduino:renesas_uno:unor4wifi.
- Arduino CLI binary: ~/.local/bin/arduino-cli.
- CLI configuration: ~/AMR/arduino/arduino-cli.yaml.
- Arduino user libraries: ~/AMR/arduino/libraries.
- Board/tool downloads: ~/.arduino15.
- Official Arduino IDE desktop download is x86-64, not native ARM64. No desktop IDE installed.

Load tools explicitly, without starting any processes:

```bash
source ~/AMR/env.bash
```

## Layout and preservation

- firmware/AmrRosBase: authoritative source copy from /home/llawliet/Arduino/AmrRosBase.
- arduino/libraries/AmrMicroRosUsb: Cortex-M4 target library, not a host x86 binary.
- arduino/libraries/AmrWire32: project-local 32-byte I2C implementation. Never link stock Wire alongside it.
- arduino/build/AmrRosBase: generated firmware artifacts, compiled on NVIDIA.
- ros2_ws/src/amr_base_ros: thin ROS entry-point adapters and offline packaging tests.
- micro_ros_ws: native Agent sources and generated ARM64 build/install artifacts.
- results/laptop-history: copied raw JSON/log evidence, not new NVIDIA hardware validation.
- results/setup: checksums, versions and build/test logs.
- backups/initial-source-snapshot.tar.gz: source/library/package snapshot excluding Python caches.

results/setup/source-sha256.txt records the original laptop transfer. Later controller integration deliberately changed only tools/teleop_bridge.py application-argument parsing to accept ROS launch remappings; MCU firmware and safety logic are unchanged. Use `sha256sum -c results/setup/source-sha256-current.txt` from ~/AMR for the current tree. The original file, original bridge backup and parsing-only diff are preserved. Both manifests cover firmware sources, libraries and transferred historical evidence. Copied source documents may contain stale status claims; preserving them is intentional.

## Firmware compile and tests

Compile only; no serial port argument and no upload:

```bash
~/.local/bin/arduino-cli --config-file ~/AMR/arduino/arduino-cli.yaml compile \
  --jobs 2 --fqbn arduino:renesas_uno:unor4wifi \
  --build-path ~/AMR/arduino/build/AmrRosBase ~/AMR/firmware/AmrRosBase
bash ~/AMR/firmware/AmrRosBase/tests/run_tests.sh
```

Native ARM64-hosted compile passed: 142392 bytes flash, 23216 bytes globals, 9552 bytes reported remaining. This is a newly compiled artifact, not proof of byte-identical firmware to the installed MCU. The MCU source and libraries are checksum-identical to the laptop. The later ROS launch argument-parsing adaptation in tools/teleop_bridge.py is separately recorded; it does not affect the MCU binary. The core WDT architecture metadata warning is retained. The micro-ROS library falls back to its existing cortex-m4 precompiled target archive when no more-specific FPU-directory variant exists; linking succeeded.

Offline firmware tests passed: six native suites including sanitizer checks, plus nine Python tests. These tests do not open serial or exercise real hardware.

## ROS package

Build and test without starting nodes:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/AMR/ros2_ws
colcon build --packages-select amr_base_ros
colcon test --packages-select amr_base_ros
colcon test-result --verbose
source install/local_setup.bash
ros2 pkg executables amr_base_ros
```

The package is recognized as ros.ament_python. Six offline adapter tests, executable discovery, argparse help checks and monitor launch argument inspection passed without starting nodes. Installed tool SHA-256 comparisons passed.

The source package's tools and config symlinks reference the canonical firmware tree. Build-generated installed tools are byte-identical copies, not independent implementations. Rebuild after changing canonical sources. Existing sibling imports are preserved by a narrow runpy adapter. All operator gates remain in the original modules.

Entry points: teleop_bridge, teleop_keyboard, watch_data, base_check and imu_stationary_check. None was started against the robot during setup. The keyboard needs an authenticated graphical desktop; only the display-manager greeter was observed during inspection, so live GUI operation is not validated.

launch/monitor.launch.py starts only a read-only monitor when an operator explicitly runs it. config/nav2_commissioning.yaml and spin_example.xml remain inactive reference fragments, not a navigation bringup. No bridge or keyboard auto-launch was added.

The package metadata uses amr-operator@example.invalid as an explicit placeholder, not a working contact. Source licensing is unchanged; no upstream firmware license was inferred.

## micro-ROS Agent: native build

Native sources match these laptop revisions:

- micro-ROS-Agent: 7c932329ad5591ef23942ef1962534258c16b000 (Jazzy).
- micro_ros_msgs: b1ef85201e5545d3e07b73f4628bb15836062573 (Jazzy).
- micro_ros_setup: b8830062d221a8b4cb5ad470b47abafdf7a9496f (Jazzy).
- XRCE Agent dependency: v2.4.3.
- Vendored spdlog: v1.9.2.

The native build completed successfully for micro_ros_setup, micro_ros_msgs and micro_ros_agent. The Agent is an ARM64 ELF; all dynamic libraries resolve. It was not started.

Compiler parallelism is limited to two jobs. Existing system dependencies and upstream vendored dependencies suffice; no privileged package installation or apt upgrade was needed. Earlier suggestions to install clang-tidy/libasio-dev were unnecessary for this selected build configuration. The upstream CMake sets a C-only clang-tidy hook, but its Agent sources are C++, so that missing tool is not invoked.

Rebuild without starting the Agent:

```bash
bash ~/AMR/micro_ros_ws/resume-build.sh
```

The build script checks the binary and dynamic libraries; it never executes the Agent. Agent startup and serial validation remain separately gated. A successful software build does not validate powered stopping, IMU calibration, electrical protections or autonomous navigation.

## Redgear Pro controller package

See ros2_ws/src/amr_gamepad_teleop/README.md. The Redgear receiver is detected through xpad at /dev/input/by-id/usb-D_Redgear_3E529650-joystick (045e:028e). Physical button/stick mapping and handset radio-loss behavior still need operator verification; receiver enumeration and cached initial state are not proof of a live handset.

The default/read-only monitor has no robot command publishers:

```bash
source ~/AMR/env.bash
ros2 launch amr_gamepad_teleop inspect.launch.py
```

The package adds explicit LB-held/A-arm/B-stop commissioning input through the existing bridge, with dedicated command topics and no automatic Agent startup, calibration, fault clearing, reconnect or rearm. A 250 ms physical-event deadline intentionally stops even a perfectly steady held stick; continuous wireless holds are not qualified. No powered movement or live robot serial integration was performed while adding the package. Fresh motor-battery-disconnected confirmation is required before the next hardware integration check.
