# 🔥 HOTSHOT – Autonomous Firefighting Robot

## 📌 Overview
**HOTSHOT** is an autonomous firefighting robot designed for hazard response scenarios.

This project integrates:
- 🚗 Autonomous driving (camera-based lane following)
- 📡 LiDAR-based obstacle detection
- 💧 Water cannon targeting system

Built using **Jetson Xavier NX + Arduino + ROS**, the system demonstrates a full-stack robotics pipeline from perception to actuation.

🏆 **Award**: Busan Capstone Design Competition – *Grand Prize (Mayor Award)*

---

## 🧠 System Architecture

```
Camera --------               --> Jetson Xavier NX --> /cmd_vel --> Arduino --> Motors
RPLiDAR -------/              │
                              ├─ Obstacle Detection
                              ├─ Lane Detection
                              └─ Motion Decision

Object Detection --> dis_x, dis_y --> Arduino --> Servo (Water Cannon)
```

---

## ⚙️ Hardware

- NVIDIA Jetson Xavier NX
- RPLiDAR
- USB Camera
- Arduino (Uno/Nano)
- DC Motors + Motor Driver
- Servo Motor (Water Cannon)

---

## 💻 Software Stack

- ROS (Melodic)
- Python (Control Node)
- C++ (Detection Processing)
- Arduino (Embedded Control)
- OpenCV

---

## 🚀 Key Features

### 1. Autonomous Driving
- Lane detection using OpenCV
- Steering control based on center deviation

### 2. Obstacle Detection
- LiDAR-based front obstacle detection
- Distance-based stop / slow logic

### 3. Fire Response System
- Target coordinates (`dis_x`, `dis_y`)
- Servo-based water cannon aiming
- Triggered water discharge

### 4. Motor Control
- Differential drive
- `/cmd_vel` → PWM conversion (Arduino)

---

## 🔌 ROS Topics

| Topic | Type | Description |
|------|------|------------|
| `/scan` | LaserScan | LiDAR data |
| `/cmd_vel` | Twist | Motion command |
| `/dis_x` | Float64 | Target X |
| `/dis_y` | Float64 | Target Y |

---

## ▶️ How to Run

```bash
roscore
roslaunch rplidar_ros rplidar.launch
rosrun hotshot main_node.py
rosrun rosserial_python serial_node.py _port:=/dev/ttyUSB0
```

---

## ⚠️ Limitations

- Sensitive to lighting conditions (lane detection)
- No path planning (stop-only obstacle handling)
- No closed-loop motor control

---

## 🔧 Future Improvements

- SLAM-based navigation
- Obstacle avoidance (not just stop)
- PID control for steering & speed
- Deep learning-based perception

---

## 📜 License
MIT License
