# E-Bot dynamic navigation — Jazzy

Separate workspace. No firmware upload. `maps/room2.yaml` and `room2.pgm` are copies, not symlinks. Static workspace and its previous behaviour remain separate. This is reactive navigation around sensed obstacles, not object tracking, velocity prediction, or new-room exploration.

## Rebuild and test without the robot

```bash
cd ~/amr_dynamic_ws
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src
source install/local_setup.bash
python3 check.py
python3 test_navigation.py
```

`dependencies.txt` lists ROS packages. Tests also use python3-serial and python3-numpy. `check.py` runs the bridge on a pseudo-terminal. `test_navigation.py` uses localhost domain 153 for Nav2, AMCL, fake odometry and synthetic laser scans. It integrates ideal velocity commands, not actual motor response, encoder quantization, wheel slip, Wi-Fi delays or Arduino dead bands. No devices are opened by these tests. Run one simulation at a time.

## Physical preview

Stop the existing navigation launch and its separately started bridge before switching. They own the same USB ports. Do not start the two hardware stacks together. The dynamic hardware launch uses domain 42 (static is 41). Current peer addresses: Jetson 192.168.1.229, laptop 192.168.1.224.

1. Jetson: `cd ~/amr_dynamic_ws && ./start.sh preview` (motor bridge listens on `/disconnected_motor_input`, not `/cmd_vel`).
2. Laptop: `~/amr_remote_view/open_dynamic.sh`. Set the robot's actual position and direction using **2D Pose Estimate** promptly after startup. If planner activation times out after 60 s, stop and relaunch. Verify the scan matches walls and a test object is marked, inflated and subsequently cleared from the costmap. The live local costmap is overlaid on the saved map.
3. Preview planning only. A 2D Goal Pose starts Nav2 but cannot move the robot in preview. It may fail its progress check. End the preview with Ctrl+C and wait for both devices to be released. Never transfer a pending goal into a powered run.
4. Only for a separately supervised powered test, `./start.sh drive` connects `/cmd_vel` to the Arduino. Repeat localization after restarting and use a new short goal in clear space. Ctrl+C ends this launch; use the physical motor disconnect if necessary. Don't test with people as obstacles. A single 245 mm scan plane cannot see objects above or below it.

## Configuration

- `robot.launch.py`: own navigation stack, map server, AMCL and wait behavior. Direct launch defaults to external sensors without hardware. `start.sh` checks for occupied ports and selects preview or drive.
- `nav.yaml`: per-source obstacle height limit 1 m, above the 0.245 m scan plane. Live LiDAR marking and ray clearing, 8 Hz local and 4 Hz global updates. DWB samples forward and rotational commands at 12 Hz with the 380 × 380 mm bounding footprint. NavFn replans at a target 3 Hz. The global static map is not overwritten by live obstacles.
- `dynamic.xml`: replanning and following run together. On planning or control failure the previous path is halted; wait 1 second then retry up to 12 times. A persistent obstruction can abort the goal. Replanning does not predict future positions of moving objects.
- Existing PWM ranges remain 20–45 straight/arc and 45–65 spin. An arc requiring the inner wheel to reverse is translated to a spin in the same direction instead of being rejected. This is an approximation: DWB velocities are not calibrated wheel speeds and physical turning response needs testing. No reverse arcs.
- Leave IMU calibration, configured axle geometry, and rear encoder conversion at 96 ticks/revolution unchanged. Reinitialize localization after moving the robot by hand or losing sensor feedback.
