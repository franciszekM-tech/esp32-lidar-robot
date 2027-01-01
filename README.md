# LidarBot — ESP32 + RPLIDAR C1 Mapping Robot (ROS 2)

A round, 3D-printed differential-drive robot that maps a room with a 360° lidar and drives itself to a point clicked on the map. An ESP32 on the robot runs micro-ROS and talks over WiFi to a laptop with ROS 2 Jazzy, SLAM Toolbox and Nav2.

![LidarBot next to the laptop running ROS 2](lidarbot_photo.jpg)

## Features

- **Live mapping** — SLAM Toolbox builds the map while the robot drives, no separate mapping step.
- **Autonomous navigation** — click a goal in RViz and Nav2 plans the path, follows it (Regulated Pure Pursuit) and avoids obstacles seen by the lidar.
- **Lidar over WiFi** — the ESP32 bridges the RPLIDAR C1 UART to a TCP socket, so the laptop reads the scanner as if it were connected by cable.
- **Closed-loop wheel control** — quadrature encoders (3840 counts per wheel revolution) and a 50 Hz PI speed controller on the ESP32.
- **Calibrated odometry** — wheel radius was checked and wheel separation corrected with straight-line and rotation tests on the real robot.
- **Safety stops** — the motors stop after 1 s without a command, or when a wheel turns the wrong way.
- **OTA updates** — new firmware is flashed over WiFi, with automatic rollback if it does not start correctly.
- **One-command start** — a single launch file starts the micro-ROS agent, odometry, lidar driver, SLAM, Nav2, keyboard teleop and RViz.
- **Simulation** — URDF model from my own CAD and a Gazebo Harmonic world with a simulated lidar.

## Hardware

- 3D-printed round chassis (200 mm base), designed in Onshape, screwed together with heat-set inserts
- ESP32 DevKit V1
- RPLIDAR C1 (360° laser scanner)
- 2x SJ01 6V gear motors with quadrature encoders
- TB6612FNG dual motor driver
- ST1167 logic level shifter (5V encoder signals to 3.3V)
- 2x 18650 cells (2S) with a BMS and a power switch
- SparkFun BabyBuck 5V regulator
- 2x caster wheels
- Breadboard and jumper wires
- Laptop with Ubuntu and ROS 2 Jazzy

![Inside of the robot, with the lidar cover taken off](lidarbot_inside.jpg)

## Wiring diagram

![Wiring diagram](lidarbot_wiring_diagram.png)

The battery feeds the motor driver directly and the 5V regulator, which powers the ESP32, the lidar and the encoders. The encoders output 5V signals, so they go through the level shifter before reaching the ESP32. The lidar is connected to the second hardware UART.

| Signal | GPIO |
|---|---|
| Left motor – PWMA | 25 |
| Left motor – AIN1 | 26 |
| Left motor – AIN2 | 27 |
| Right motor – PWMB | 13 |
| Right motor – BIN1 | 32 |
| Right motor – BIN2 | 33 |
| Motor driver – STBY | 4 |
| Left encoder – A / B | 34 / 35 |
| Right encoder – A / B | 18 / 19 |
| Lidar TX → ESP32 RX2 | 16 |
| Lidar RX ← ESP32 TX2 | 17 |

## Code

| File | Runs on | What it does |
|---|---|---|
| [`robot_microros_v3_2.ino`](robot_microros_v3_2.ino) | ESP32 | micro-ROS node, PI wheel control, encoders, lidar TCP bridge, OTA |
| [`robot.launch.py`](robot.launch.py) | Laptop | Starts everything, sets the SLAM Toolbox and Nav2 parameters |
| [`odom_node.py`](odom_node.py) | Laptop | Turns wheel ticks into `/odom`, TF and `/joint_states` |
| [`lidar_reset.py`](lidar_reset.py) | Laptop | Resets the lidar over TCP before its driver starts |
| [`robot.rviz`](robot.rviz) | Laptop | RViz view: map, costmaps, path, scan, robot model |
| [`lidar_bot.urdf.xacro`](lidar_bot.urdf.xacro) | Laptop | Robot model (used by the real robot and by Gazebo) |
| [`gazebo.launch.py`](gazebo.launch.py), [`room.sdf`](room.sdf) | Laptop | Gazebo simulation in a 4 x 3 m room |

(Comments and log messages in the code are in Polish.)

ROS 2 topics used by the ESP32 node (`esp32_robot`):

| Topic | Type | Direction | Meaning |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | to robot | Target linear and angular velocity |
| `/wheel_ticks` | `std_msgs/Int32MultiArray` | from robot | Left and right encoder counts, every 50 ms |
| `/wheel_debug` | `std_msgs/Float32MultiArray` | from robot | Target and measured speed of each wheel |
| `/enc_diag` | `std_msgs/Int32MultiArray` | from robot | Encoder decoding errors |

## Getting started

1. On the laptop install ROS 2 Jazzy with `slam_toolbox`, `nav2_bringup`, `teleop_twist_keyboard`, `xacro` and `xterm`, and build the micro-ROS agent in `~/microros_ws`.
2. Clone [`sllidar_ros2`](https://github.com/Slamtec/sllidar_ros2) into `~/ros2_ws/src`.
3. Create two packages next to it and copy the files into them:
   - `lidar_bot_description` (ament_cmake) — `urdf/lidar_bot.urdf.xacro`, `launch/gazebo.launch.py`, `worlds/room.sdf`
   - `lidar_bot_bringup` (ament_python) — `lidar_bot_bringup/odom_node.py`, `lidar_bot_bringup/lidar_reset.py`, `launch/robot.launch.py`, `rviz/robot.rviz`, with `odom_node` and `lidar_reset` added as `console_scripts`
4. Create `robot_secrets.h` in an Arduino library folder called `robot_secrets`:

   ```cpp
   #pragma once
   #define ROBOT_WIFI_SSID "your_network"
   #define ROBOT_WIFI_PASS "your_password"
   ```
5. Set `AGENT_IP` in the sketch to the laptop's IP address. Flash it to the ESP32 with the `micro_ros_arduino` library and the *Minimal SPIFFS* partition scheme.
6. Build with `colcon build --symlink-install`, source the workspace and start the robot:

   ```bash
   ros2 launch lidar_bot_bringup robot.launch.py esp_ip:=<ESP32 IP>
   ```
7. Drive around with the keyboard window to build the map, or use **2D Goal Pose** in RViz to send the robot somewhere.

The launch file also accepts `slam:=false`, `nav:=false` and `teleop:=false`.

The STL meshes of the chassis are not in this repository. Add your own files in `lidar_bot_description/meshes`, or remove the mesh visuals from the xacro.

## Demo

I set a goal on the live map in RViz, Nav2 plans the path, and the robot drives there on its own.

A demo video is included in [`lidarbot_demo.mp4`](lidarbot_demo.mp4).
