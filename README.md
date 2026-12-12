# Autonomous Mobile Robot Navigation & Sensor Fusion Stack (ROS)

**Author:** Ishan Ghai\
**Project Type:** Final Year Engineering / Robotics Project

> A full-stack autonomous navigation and state estimation package built in C++ and Python for a differential-drive mobile rover. Developed and validated across both Gazebo simulation and physical hardware, featuring from-scratch kinematic odometry, an 8-state Kalman Filter, Stanley & Pure Pursuit path tracking, multi-sensor obstacle avoidance, and a custom teleoperation GUI.

---

## Project Highlights & Engineering Focus

Rather than relying purely on black-box navigation packages, the core algorithms in this repository were implemented from first principles to handle real-world hardware constraints:

* **Calibrated Wheel Odometry (`create_odom.cpp`):** Converts raw quadrature encoder counts into differential-drive pose and velocity estimates. Incorporates experimentally tuned left/right wheel scaling factors (`K_LEFT`, `K_RIGHT`) to compensate for motor asymmetry, uneven friction, and wheel diameter tolerances—eliminating systematic heading drift during straight-line motion.
* **From-Scratch 8-State Kalman Filter (`kf4.cpp`):** Fuses wheel encoder odometry (`/raw_odom`), IMU linear acceleration and angular velocity (`/imu`), and velocity control inputs (`/key_input`) to estimate $[x, y, \theta, v_x, v_y, \omega, a_x, a_y]^T$. Includes explicit state-transition ($A$), control ($B$), covariance ($P, Q, R$) updates, and Gauss-Jordan matrix inversion.
* **Path Tracking Controllers (`stan_control.cpp`, `new_pure3.cpp`):**
  * **Stanley Controller:** Minimizes both cross-track error and heading error relative to recorded waypoints, with steering angle clamping for hardware safety.
  * **Pure Pursuit Controller:** Implements dynamic lookahead distance adjustment based on path curvature alongside a PID speed controller.
* **Multi-Sensor Reactive Obstacle Avoidance (`ros_ard.cpp`, `stan_lidar.cpp`):**
  * **Hardware Ultrasonic Array:** Monitors 5 ultrasonic sensors (front, front-left, front-right, left-side, right-side). Pauses waypoint tracking upon obstacle detection (`<= 25 cm`) and engages a side-wall PD controller (`target = 19 cm`) to navigate around obstacles.
  * **2D LiDAR Avoidance:** Parses `/scan` ranges across a $140^\circ$ forward arc (`-70°` to `+70°`) to execute reactive steering maneuvers in simulation.
* **Custom Waypoint & Teleoperation Tooling (`windows_gui.py`, `fetch_waypoint_stan.cpp`):** A Python/Tkinter operator interface providing keyboard driving, live 2D trajectory plotting, and state flags (`/flag`) to record, pause, and export global `(x, y, yaw)` waypoints.

---

## Repository Structure

| File | ROS Node | Role |
| :--- | :--- | :--- |
| `create_odom.cpp` | `create_odom` | Differential-drive kinematics & wheel-bias calibration from encoder ticks. |
| `kf4.cpp` | `KF_NODE` | 8-state Kalman Filter fusing `/raw_odom`, `/imu`, and control inputs into `/state_estimate`. |
| `fetch_waypoint_stan.cpp` | `fetch_waypoints` | Logs `(x, y, yaw)` waypoints every `0.5 m` of travel and writes them to a `.txt` file. |
| `stan_control.cpp` | `stan` | Core Stanley path-tracking controller (configurable for Gazebo or real hardware). |
| `ros_ard.cpp` | `stanley_controller` | Hardware Stanley controller integrated with 5 ultrasonic sensors and side-wall PD avoidance. |
| `stan_lidar.cpp` | `stan_lidar_node` | Stanley controller integrated with 2D LiDAR (`/scan`) obstacle avoidance. |
| `new_pure3.cpp` | `pure_node3` | Pure Pursuit controller with dynamic lookahead and PID velocity control (Gazebo). |
| `windows_gui.py` | `robot_gui_controller` | Tkinter GUI for teleoperation, live path visualization, and waypoint recording controls. |

---

## Hardware & Software Stack

* **Middleware:** ROS 1 (`roscpp`, `rospy`)
* **Standard ROS Packages:** `std_msgs`, `geometry_msgs`, `nav_msgs`, `sensor_msgs`, `tf`, `tf2`, `tf2_ros`, `tf2_geometry_msgs`
* **C++ Dependencies:** `Eigen3`
* **Python Dependencies:** `tkinter` (`python3-tk`)
## Hardware Overview

LunarNav runs on an **Arduino Mega 2560** wired to an onboard **ROS PC**, using the following core hardware for navigation, motion, and obstacle avoidance:

| Component | Qty | Summary |
| :--- | :--- | :--- |
| **Wheel Encoders (DC Gear Motors)** | 2 | 12V, 178 RPM rear drive motors with quadrature encoders (616 counts/rev, 20.1 cm wheel circumference) for odometry. |
| **IMU (MPU-6050)** | 1 | 3-axis accelerometer and gyroscope over I2C tracking yaw and acceleration, fused with encoder data in a Kalman filter. |
| **Ultrasonic Sensors** | 5 | Short-range distance sensors (front, front-left, front-right, left, right) detecting obstacles within 19 cm. |
| **Drive & Motor Control** | — | Four additional **TT gear motors** for 6-wheel traction, driven alongside the rear motors via **L298N H-bridge motor drivers. |


---
 Demo Video

[![LunarNav Real-World Demo — Linear Kalman Filter & Stanley Controller](https://img.youtube.com/vi/kvEUppJtgTY/maxresdefault.jpg)](https://youtu.be/kvEUppJtgTY?si=7tWq4ytGUOKKXw0F)

*Click the image above to watch the real-world hardware test running the Linear Kalman Filter for pose estimation and the Stanley Controller for path tracking.*
## Installation & Build

1. **Clone into your Catkin workspace:**

   ```bash
   cd ~/catkin_ws/src
   git clone https://github.com/Ishan-Ghai23/Final_year_Project.git

   ```

2. **Compile the package:**

   ```bash
   cd ~/catkin_ws
   catkin_make
   source devel/setup.bash
   ```

3. **Make the GUI script executable:**

   ```bash
   chmod +x src/<package_name>/scripts/windows_gui.py
   ```

---

## Running the System

### 1. Start State Estimation (Hardware)

Launch the encoder odometry node and the Kalman Filter:

```bash
rosrun <package_name> create_odom
rosrun <package_name> kf4
```

### 2. Record a Waypoint Path

Launch the waypoint logger alongside the operator GUI:

```bash
rosrun <package_name> fetch_waypoints
rosrun <package_name> windows_gui.py
```

* **Teleoperation Controls:** `W` (Forward), `S` (Reverse), `A`/`D` (Steer), `Left`/`Right` Arrows (Rotate in place), `Space` (Brake).
* **Recording Controls:**
  * **Resume (`R`):** Begins logging `(x, y, yaw)` poses every `0.5 m`.
  * **Pause (`F`):** Pauses waypoint collection.
  * **Stop (`C`):** Ends recording and prompts in the terminal for an output filename (e.g., `track1.txt`).

**Waypoint File Format:**

```text
X: 0.52 Y: 0.01 Yaw: 0.02
X: 1.04 Y: 0.05 Yaw: 0.08
X: 1.51 Y: 0.22 Yaw: 0.31
```

### 3. Execute Autonomous Navigation

Run the desired controller node and enter your saved waypoint filename when prompted:

* **Hardware Stanley + Ultrasonic Avoidance:**

  ```bash
  rosrun <package_name> ros_ard
  ```
* **Standalone Stanley Controller:**

  ```bash
  rosrun <package_name> stan_control
  ```
* **Simulation Stanley + LiDAR Avoidance:**

  ```bash
  rosrun <package_name> stan_lidar
  ```
* **Simulation Pure Pursuit + PID Speed Control:**

  ```bash
  rosrun <package_name> new_pure3
  ```

---

## ROS Topic Interface

| Topic | Message Type | Publisher(s) | Subscriber(s) | Purpose |
| :--- | :--- | :--- | :--- | :--- |
| `/left_encoder`, `/right_encoder` | `std_msgs/Int32` | Hardware MCU | `create_odom` | Raw wheel encoder ticks |
| `/raw_odom` | `nav_msgs/Odometry` | `create_odom` | `kf4` | Unfiltered encoder odometry |
| `/imu`, `/imu/data_raw` | `sensor_msgs/Imu` | IMU Driver | `kf4`, `ros_ard` | Linear acceleration & yaw rate |
| `/state_estimate` | `nav_msgs/Odometry` | `kf4` | `stan_control`, `ros_ard` | Kalman-filtered robot pose & twist |
| `/odom` | `nav_msgs/Odometry` | Gazebo / Odometry | `fetch_waypoints`, `new_pure3`, `stan_lidar`, `windows_gui` | Simulation or primary odometry |
| `/ultra_*` | `std_msgs/Float32` | Arduino / MCU | `ros_ard` | Ultrasonic distances in cm (`front`, `left`, `right`, `left_side`, `right_side`) |
| `/scan` | `sensor_msgs/LaserScan` | LiDAR / Gazebo | `stan_lidar` | 2D laser scan for obstacle avoidance |
| `/flag` | `std_msgs/String` | `windows_gui` | `fetch_waypoints` | Waypoint recording state (`R`, `F`, `C`) |
| `/waypoint` | `nav_msgs/Path` | All Controllers | RViz | Planned trajectory visualization |
| `/cmd_vel`, `/key_input` | `geometry_msgs/Twist` | Controllers / GUI | Motor Driver / Gazebo | Linear & angular velocity commands |

---

## Key Calibrated & Tuned Parameters

* **Kinematics & Wheel Calibration (`create_odom.cpp`):**
  * Encoder resolution: `11 CPR × 56 gear ratio = 616 counts/rev`
  * Wheel circumference: `20.1 cm` | Wheelbase: `34.0 cm`
  * Drift correction gains: `K_LEFT = 1.0`, `K_RIGHT = 0.992`
* **Stanley Controller (`stan_control.cpp`, `ros_ard.cpp`, `stan_lidar.cpp`):**
  * Cross-track gain (`gain_k`): `1.5` (hardware) / `2.5` (simulation)
  * Max steering angle (`stan_max`): `1.2 rad`
  * Waypoint capture radius (`threshold`): `0.5 m`
* **Obstacle Avoidance:**
  * **Ultrasonic (`ros_ard.cpp`):** Trigger threshold `25.0 cm`; side-wall PD target `19.0 cm` (`Kp = 12.0`, `Kd = 0.15`).
  * **LiDAR (`stan_lidar.cpp`):** Trigger threshold `< 0.9 m` within `[-70°, +70°]`.
