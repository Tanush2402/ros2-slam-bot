# 2D SLAM bot

Working on a small differential-drive robot for indoor mapping. The Raspberry Pi runs ROS 2 and SLAM Toolbox, and the ESP32 takes care of the motors and encoders. The LD19 provides the laser scan. This is the current integration candidate; physical mapping is still to be tested.

## Hardware

- Raspberry Pi 4B (4 GB), Ubuntu 24.04, ROS 2 Jazzy
- ESP32, two Johnson 60 RPM geared motors with encoders
- MDD20A / RMCS-2305 PWM-direction motor driver, 12.6 V battery system
- LD19 2D LiDAR over USB-to-UART at 230400 baud
- PS4 controller for manual mapping

| Signal | Left GPIO | Right GPIO |
| --- | --- | --- |
| PWM | 18 | 4 |
| DIR | 13 | 15 |
| Encoder A | 32 | 27 |
| Encoder B | 33 | 26 |

Wheel radius: 0.0367 m. Track width: 0.239 m. Starting CPR: 3510 per wheel revolution (A rising edge, 1x). The CPR and motor/encoder signs must be measured on the actual robot. See [calibration](docs/bringup.md). The MPU6050 is not used in this first version.

## How it works

```text
PS4 -> /joy1 -> ps4_node -> /cmd_vel1 -> micro-ROS -> ESP32 PI -> motors
                                                        |
                                                     encoders
                                                        |
                                            /wheel_ticks (10 Hz)
                                                        |
                                                  wheel_odom
                                                        |
                                                      /odom
LD19 -> /scan --------------------------------------> SLAM Toolbox -> /map
```

TF tree: `map -> odom -> base_link -> base_laser`. SLAM Toolbox owns map to odom, wheel_odom owns odom to base_link, and the launch file publishes the measured static laser transform. No URDF, EKF or navigation stack is needed for this mapping setup.

The ESP32 retains the existing [drive controller](https://github.com/Tanush2402/differential-drive-controller) and publishes an extra Int64MultiArray on /wheel_ticks: `[left_total, right_total, elapsed_us, boot_id]`. Counts are signed and cumulative, so a missed packet does not lose ticks. The Pi uses elapsed microcontroller time for velocity and its own ROS reception clock for TF stamps. This assumes low serial latency; it is not hardware clock synchronization. Restart odometry and mapping if the firmware reboots or a telemetry gap exceeds one second.

## Install on the Pi

Clone this repo and run setup. ROS 2 Jazzy must already be installed.

```bash
git clone https://github.com/Tanush2402/ros2-slam-bot.git
cd ros2-slam-bot
bash setup.sh
```

Setup installs ROS dependencies, downloads the LD19 upstream driver and builds the workspace with C++17. It does not install a second micro-ROS agent. Use the existing Jazzy agent workspace (for example `~/microros_ws/install/setup.bash`) or install the agent from the official [micro-ROS setup](https://github.com/micro-ROS/micro_ros_setup/tree/jazzy). The driver is built from source and its checkout SHA is printed; this exact build has not been run on the Pi yet.

Add serial permissions once if needed and log out/in afterwards:

```bash
sudo usermod -aG dialout "$USER"
ls -l /dev/serial/by-id/
```

Use distinct persistent device paths for the ESP32 and LiDAR. Do not guess which ttyUSB device is which. If by-id paths are absent, use `/dev/serial/by-path/` or verify ports by unplugging one device at a time.

## Flash and test the ESP32

Open [drive_controller.ino](firmware/drive_controller/drive_controller.ino) in Arduino IDE. Use the matching ESP32 board core and Jazzy micro_ros_arduino library. This is the existing PI firmware with cumulative tick publishing added; the ROS topic, pinout and initial gains are preserved. Set measured CPR and direction signs before testing. Close Serial Monitor before starting the agent.

Use an independent motor power cutoff. Start with wheels raised and motor power disconnected. Verify the original controller bench tests before enabling motion.

## Run

Terminal 1 (adjust the agent workspace path and serial device):

```bash
source /opt/ros/jazzy/setup.bash
source ~/microros_ws/install/setup.bash
source env.sh
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200
```

Terminal 2: first check all transforms and sensors without mapping or joystick commands. Set the LiDAR path and measured position relative to the center of the wheel axle. x is forward, y is left, z is up (metres); yaw in radians is positive counterclockwise. The laser must be mounted horizontally. Replace every value in angle brackets before executing:

```bash
source env.sh
ros2 launch slam_bot robot.launch.py \
  lidar_port:=<LD19-device> lidar_x:=<x> lidar_y:=<y> \
  lidar_z:=<z> lidar_yaw:=<yaw> mapping:=false teleop:=false
```

If measured CPR differs from 3510, pass `cpr_left:=... cpr_right:=...` and update the firmware CPR array to the same values. For a changed wheel radius or track width, update the values in both firmware and the odometry node. Check the [bring-up notes](docs/bringup.md) before moving the robot.

After checking the sensors, stop terminal 2 and rerun the same launch with `mapping:=true teleop:=true`. This starts the joystick node, PI command publisher, LiDAR driver, static TF, odometry and async SLAM Toolbox. Keep the original drive_teleop node stopped so only one publisher controls /cmd_vel1. Hold button 9 to drive with joystick axes 1 and 2; verify mapping before motor power is enabled. Release the button to command zero. No autonomous obstacle avoidance is active: drive manually at low speed and watch for obstacles.

## View and save the map

For lower load, run RViz on the laptop with ROS 2 Jazzy, the same domain 42 and Fast DDS, on the same network. Set Fixed Frame to `map`, add Map (`/map`, transient local), LaserScan (`/scan`, best effort) and TF. For initial checks use `base_link` or `odom` as fixed frame. RViz is optional on the Pi.

```bash
source env.sh
mkdir -p maps
ros2 run nav2_map_server map_saver_cli -f "$PWD/maps/room"
```

This saves room.yaml and room.pgm. Only the map-saving utility is used from Nav2, not the navigation stack. Save before stopping SLAM. To preserve the pose graph too:

```bash
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$PWD/maps/room'}"
```

## Tests

```bash
bash tests/run.sh
```

The host tests exercise wheel kinematics, encoder scale conversion, rotation, arcs, reverse motion and PI limits. They do not validate the ROS 2 or ESP32 build, serial timing, motor safety or mapping accuracy.

References: [LD19 launch and driver](https://github.com/ldrobotSensorTeam/ldlidar_stl_ros2), [SLAM Toolbox Jazzy](https://github.com/SteveMacenski/slam_toolbox/tree/jazzy). No repository-wide license selected.
