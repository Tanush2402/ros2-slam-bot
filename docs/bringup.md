# Bring-up

## Calibrate before mapping

1. With power off to the motors, count A rising edges over several complete output-wheel revolutions. Divide total counts by revolutions. Set CPR[0] and CPR[1] in the firmware and pass the same values to the launch file. The initial 3510 is an assumption, not a measured result.
2. Check that manually rotating both wheels forward produces positive ticks. Set ENC_SIGN if necessary. Check motor polarity separately with the bench sketches in the drive-controller repository. Never run PI with reversed encoder feedback.
3. Measure the wheel radius under load and the distance between wheel contact centers. Use these values on both ESP32 and Pi.
4. Measure laser x, y, z from the axle midpoint and determine yaw from the scan of a known object in front of the robot. The scanner's mechanical front is not necessarily its scan zero. Use ROS axes x forward, y left, z up. Do not assume yaw is zero without checking. Ensure the scan plane is horizontal and the robot body is not blocking it.
5. Use a regulated supply suitable for each device, common ground where required, and a physical motor cutoff. Do not connect 5 V encoder or serial logic directly to ESP32 GPIO. Check driver, encoder and LiDAR electrical specifications.

## Check ROS before motion

```bash
ros2 node list
ros2 topic list -t
ros2 topic echo /wheel_ticks --qos-reliability best_effort --once
ros2 topic hz /wheel_ticks
ros2 topic echo /scan --qos-reliability best_effort --once
ros2 topic hz /scan
ros2 topic echo /odom --once
ros2 run tf2_ros tf2_echo base_link base_laser
ros2 run tf2_ros tf2_echo odom base_link
```

Expected: four integer fields in wheel_ticks; the first two should change when wheels are moved by hand, elapsed time should increase and boot ID should stay fixed. Odometry should move forward for two positive equal deltas and rotate left if the right wheel moves faster. Approximate target telemetry rate is 10 Hz. Laser frame should be base_laser. Check a known front obstacle in RViz before starting mapping. If using simulated messages for diagnostics, stop the real publishers first.

## Mapping

After sensor checks, enable mapping and confirm `ros2 lifecycle get /slam_toolbox` reports active. Drive slowly using the verified joystick setup. Map an uncluttered area first, then return near the start to check loop closure. Avoid abrupt turns, wheel slip and moving objects. The current configuration uses 5 cm cells, 0.10 m / 0.15 rad scan-insertion thresholds and an 8 m mapping range cap. These are starting values, not measured optima.

If scans are dropped, check /scan stamps, the TF tree, QoS, Pi clock and tick arrival rate. The Pi uses receive-time stamps; long or variable serial latency can degrade mapping. If the ESP32 restarts or ticks go stale for over a second, stop motion and restart odometry and SLAM together. No fake fresh odometry is published after a fault. Software is not a substitute for the independent motor power cutoff.

## Record after actual tests

| Check | Result |
| --- | --- |
| Firmware and ROS workspace compile | Pending |
| Encoder CPR and sign, both wheels | Pending |
| LD19 scan orientation and mounting | Pending |
| Drive straight and rotate (odom comparison) | Pending |
| Command timeout and physical cutoff | Pending |
| First map and loop closure | Pending |

Record software versions, driver commit, calibration, actual distance, odometry distance, map screenshot and observed issues. Do not treat the initial settings as validated results.
