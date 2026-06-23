<div align="center">

# 🪐 NAMO — Nexus Astro-Terrain Monitoring Rover

### *ROS-Enabled Autonomous Exploration Platform with Jetson Nano, LiDAR Mapping & 6-DOF Robotic Arm*

<br>

<img src="docs/images/namo_banner.jpg" alt="NAMO Rover Cover" width="550"/>

<br><br>

[![ROS 2](https://img.shields.io/badge/ROS-2--Humble-22314E?style=for-the-badge&logo=ros&logoColor=white)](https://ros.org)
[![Nvidia Jetson](https://img.shields.io/badge/Nvidia-Jetson%20Nano-76B900?style=for-the-badge&logo=nvidia&logoColor=white)](https://developer.nvidia.com/embedded/jetson-nano)
[![Arduino](https://img.shields.io/badge/Arduino-Mega%202560-00979D?style=for-the-badge&logo=arduino&logoColor=white)](https://arduino.cc)
[![Python](https://img.shields.io/badge/Python-3.8+-3776AB?style=for-the-badge&logo=python&logoColor=white)](https://python.org)
[![OpenCV](https://img.shields.io/badge/OpenCV-5C3EE8?style=for-the-badge&logo=opencv&logoColor=white)](https://opencv.org)
[![License](https://img.shields.io/badge/License-MIT-22C55E?style=for-the-badge)](LICENSE)

<br>

**NAMO (Nexus Astro-Terrain Monitor Rover) is an advanced autonomous space exploration rover designed for extreme planetary terrains. Built with a Rocker-Bogie suspension and driven by six high-torque encoder motors, NAMO is governed by an Nvidia Jetson Nano executing ROS (Robot Operating System) node handling. Featuring 2D SLAM mapping via RPLiDAR, real-time object classification via Raspberry Pi 4, and a 6-DOF robotic arm for sample retrieval, NAMO represents a robust, distributed computing model for extraterrestrial exploration.**

[🚀 Quick Start](#-quick-start) · [🏗️ System Architecture](#%EF%B8%8F-system-architecture) · [🔧 Hardware](#-hardware-components) · [📸 Gallery](#-project-gallery) · [🔌 Circuit & Wiring](#-circuit--wiring)

</div>

---

## 📌 Table of Contents

- [Highlights](#-highlights)
- [Why NAMO?](#-why-namo)
- [Key Features](#-key-features)
- [System Architecture](#%EF%B8%8F-system-architecture)
- [Project Gallery](#-project-gallery)
- [How It Works](#-how-it-works)
- [Hardware Components](#-hardware-components)
- [Software Stack](#-software-stack)
- [Repository Structure](#-repository-structure)
- [Quick Start](#-quick-start)
- [Circuit & Wiring](#-circuit--wiring)
- [Demo Video](#-demo-video)
- [Roadmap](#%EF%B8%8F-roadmap)
- [Contributing](#-contributing)
- [License](#-license)

---

## ✨ Highlights

<table>
<tr>
<td width="50%">

🗺️ **LiDAR SLAM Mapping** — 2D real-time environment mapping using RPLiDAR with ROS mapping nodes.

🧠 **Nvidia Jetson Nano Core** — High-level sensor fusion, path planning, and ROS orchestration.

🦾 **6-DOF Robotic Arm** — Multifunctional robotic hand with stepper actuators for sample collection.

🤖 **6-Wheel Rocker-Bogie** — Passive suspension system engineered for maximum climbing stability.

📷 **AI Vision Node** — Raspberry Pi 4 vision co-processor running OpenCV object identification.

📡 **Secure LoRa Link** — RFM95-based long-range secure telemetry (1–10 km range).

</td>
<td width="50%" align="center">

<img src="docs/images/cad_model_1.png" alt="NAMO CAD Geometry" width="100%"/>

</td>
</tr>
</table>

---

## 💡 Why NAMO?

Planetary exploration vehicles face extreme challenges in rough, unstructured terrains while requiring long-range secure data links, local target evaluation, and modular sample collection mechanisms. Traditional single-purpose rovers suffer from centralized processing bottlenecks and low physical adaptability. NAMO solves this via a modular, distributed controller network:

| ❌ Exploration Challenges | ✅ NAMO Integrated Solutions |
|---|---|
| Terrain blockages and high-slope slippage | Rocker-Bogie mechanism with 6-wheel high-torque rubber grip drive |
| Centralized CPU bottlenecks in visual SLAM | Dual computing: Jetson Nano handles ROS/SLAM while Pi 4 runs OpenCV |
| Short-range telemetry drops in valleys | RFM95 secure LoRa transceiver link operating up to 10 km range |
| Inability to interact with physical targets | 6-DOF robotic manipulator arm driven by NEMA 17 & servos |
| Power failure in long-duration field tasks | Solar backup controller assisting a high-capacity 4-cell Li-ion pack |

---

## 🚀 Key Features

<table>
<tr>
<td align="center" width="33%">
<h3>🗺️ SLAM Mapping</h3>
<p>2D occupancy grid generation using RPLiDAR sensor data and ROS 2 mapping nodes</p>
</td>
<td align="center" width="33%">
<h3>🦾 6-DOF Manipulation</h3>
<p>Precision sample pick-and-place powered by NEMA 17 stepper + MG996R servos</p>
</td>
<td align="center" width="33%">
<h3>🧠 Dual Compute</h3>
<p>Jetson Nano coordinating control loop + Raspberry Pi 4 handling OpenCV target tracking</p>
</td>
</tr>
<tr>
<td align="center" width="33%">
<h3>🕷️ Rocker-Bogie Drive</h3>
<p>Passive articulation suspension that climbs over obstacles up to 2x wheel diameter</p>
</td>
<td align="center" width="33%">
<h3>📡 Secure LoRa</h3>
<p>RFM95 915MHz telemetry link for encrypted control commands up to 10 km</p>
</td>
<td align="center" width="33%">
<h3>⚙️ DC Servo Loop</h3>
<p>Arduino Mega closed-loop motor drive via RMCS2303 DC Servo drivers</p>
</td>
</tr>
</table>

---

## 🏗️ System Architecture

NAMO features a **hierarchical distributed processing architecture**. High-level computations (ROS nodes, pathfinding, lidar processing) run on the **Nvidia Jetson Nano**. Object classification tasks run on the **Raspberry Pi 4**, while the **Arduino Mega** manages time-sensitive hardware controls (motor kinematics, servo sweeps, and sensor polling).

```
 ┌────────────────────────────────────────────────────────┐
 │              🧠 CORE COMPUTING LAYER (Jetson Nano)     │
 │                                                        │
 │   ┌───────────────┐     ┌───────────────┐     ┌────┐   │
 │   │  📡 RPLiDAR   │────▶│   ROS Core    │────▶│ROS │   │
 │   │  (2D mapping) │     │ (SLAM nodes)  │     │Node│   │
 │   └───────────────┘     └───────────────┘     └─┬──┘   │
 │                                                 │      │
 └─────────────────────────────────────────────────┼──────┘
                                                   │ USB Serial
                                                   ▼
 ┌────────────────────────────────────────────────────────┐
 │            ⚙️ LOW-LEVEL INTERFACE (Arduino Mega)      │
 │                                                        │
 │            ┌────────────────────────────────┐          │
 │            │        locomotion Kinematics   │          │
 │            │   - w_r / w_l velocity maps    │          │
 │            │   - Encoder ticks publisher    │          │
 │            └───────────────┬────────────────┘          │
 │                            │                           │
 └────────────────────────────┼───────────────────────────┘
                              │ Modbus RTU / Serial
                              ▼
 ┌────────────────────────────────────────────────────────┐
 │            🔌 ACTUATION LAYER (DC Servo Drives)        │
 │                                                        │
 │  ┌──────────────────────────────────────────────────┐  │
 │  │      4x RMCS-2303 DC Motor Closed-Loop Drivers   │  │
 │  │      - FL, RL, FR, RR high-torque drive wheels   │  │
 │  └──────────────────────────────────────────────────┘  │
 └────────────────────────────────────────────────────────┘
```

### Locomotion Kinematics Flow

```
Jetson Nano (ROS Twist Msg /cmd_vel) ──▶ Arduino Mega (Kinematic Split) 
                                                  │
                         ┌────────────────────────┴────────────────────────┐
                         ▼                                                 ▼
            Left Wheels (PWM & Dir)                           Right Wheels (PWM & Dir)
    - 2x RMCS2303 Motor Controller                    - 2x RMCS2303 Motor Controller
    - Encoder ticks feedback loop                     - Encoder ticks feedback loop
```

---

## 📸 Project Gallery

<div align="center">

### 🤖 The Physical Assembly
*Actual planetary explorer hardware showcasing the PVC rocker-bogie frame, drives, and sensor deck.*

| | |
|:---:|:---:|
| <img src="docs/images/prototype_side.png" alt="Side Profile" width="100%"/> <br> **Side Profile of Rocker-Bogie Suspension** | <img src="docs/images/prototype_top.png" alt="Top Profile" width="100%"/> <br> **Chassis Deck with Jetson Nano & LiDAR Mount** |
| <img src="docs/images/prototype_angle.png" alt="Angle Profile" width="100%"/> <br> **Assembled Chassis Angle View** | <img src="docs/images/namo_banner.jpg" alt="Cover View" width="100%"/> <br> **Webcam Turret & Solar Panel Deck** |

<br>

### 📐 Computer-Aided Design (CAD) Models
*Precise SolidWorks 3D CAD modeling developed during the structural simulation phase.*

| | |
|:---:|:---:|
| <img src="docs/images/cad_model_1.png" alt="CAD Elevation" width="100%"/> <br> **Elevational Assembly Model** | <img src="docs/images/cad_model_2.png" alt="CAD Chassis Isometric" width="100%"/> <br> **Rocker-Bogie Geometry and Wheel Hubs** |
| <img src="docs/images/cad_model_3.png" alt="CAD Arm Zoom" width="100%"/> <br> **Detailed 6-DOF Robotic Arm Mechanism** | <img src="docs/images/cad_model_1.png" alt="CAD Rear CAD" width="100%"/> <br> **Rear Suspension Layout** |

<br>

### 🗺️ RPLiDAR 2D SLAM Mapping Result
*Real-time occupancy grid mapping generated by NAMO's lidar sensor and ROS nodes.*

<img src="docs/images/court_mapping.png" alt="Basketball Court LiDAR Map" width="600"/>

*2D mapping validation on college Basketball Court (generated via RPLiDAR)*

</div>

---

## ⚙️ How It Works

### Kinematic Translation Loop
1. **ROS Node Polls Command**: The Jetson Nano ROS node reads target velocities from `/cmd_vel` (Twist msg) and forwards them to Arduino Mega via serial.
2. **Kinematic Computation**: The Arduino divides the linear velocity ($v$) and angular velocity ($\omega$) requests into target angular wheel speeds:
   $$\omega_r = \frac{v}{r} + \frac{\omega \cdot d}{2 \cdot r}$$
   $$\omega_l = \frac{v}{r} - \frac{\omega \cdot d}{2 \cdot r}$$
3. **PWM Modulation**: Arduino translates the wheel speeds into PWM values via the `mapFloat` function and sends them to the RMCS2303 servo drives.
4. **Encoder Feedback**: Drives calculate relative encoder feedback, which the Arduino publishes back to ROS `/left_ticks` and `/right_ticks` topics for odometry computation.

---

## 🔧 Hardware Components

<div align="center">

| # | Component | Qty | Role |
|:---:|:---|:---:|:---|
| 1 | **ARM NVIDIA Jetson Nano Devkit** | 1 | Central ROS controller / path finding |
| 2 | **Arduino Mega 2560** | 1 | Real-time motor kinematics and encoder polling |
| 3 | **Raspberry Pi 4 (2GB)** | 1 | Vision co-processor for object identification |
| 4 | **RPLiDAR A1 M8** | 1 | 360° laser scanner for SLAM mapping |
| 5 | **RMCS-2303 DC Servo Drive** | 4 | Closed-loop DC motor driver boards |
| 6 | **RFM95 LoRa Transceiver Module** | 2 | Secure 915MHz telemetry link |
| 7 | **Encoder Motors N25** | 6 | High-torque wheel drive motors |
| 8 | **Servo Motor MG996R** | 6 | 6-DOF Robotic Arm joint actuators |
| 9 | **NEMA 17 Stepper Motor** | 1 | Robotic arm base rotation actuator |
| 10 | **Buck Converter 10A DC-DC** | 1 | Step-down voltage regulator for Jetson / RPi |
| 11 | **Li-ion Battery Pack (18650)** | 1 | 14.8V 4S power cell array |
| 12 | **Monocrystalline Solar Panel** | 1 | Secondary auxiliary battery charging |

</div>

---

## 💻 Software Stack

| Library / Tool | Role | Category |
|:---|:---|:---|
| **ROS (Humble/Noetic)** | Robotics middleware, node coordination | 🤖 Middleware |
| **OpenCV 4.8** | Visual target tracking and webcam filters | 📷 Vision |
| **RPLiDAR ROS Driver** | Pointcloud to LaserScan topic converter | 📡 Drivers |
| **gmapping / Cartographer** | Real-time 2D occupancy grid generation | 🗺️ SLAM |
| **PySerial** | Jetson Nano ↔ Arduino serial interface | 🔌 Comm |

---

## 📁 Repository Structure

```
Namo-Nexus-Astro-Terrain-Monitoring-Rover/
│
├── 📄 LICENSE                              # MIT License
├── 📄 .gitignore                           # Git ignore rules
├── 📋 requirements.txt                     # Python dependencies
├── 📄 README.md                            # This documentation file
│
├── 🧠 src/                                 # Source code
│   └── firmwares/
│       └── namo_motor_driver/              # Arduino Mega Control code
│           ├── namo_motor_driver.ino       # Kinematics and ROS integration
│           └── MapFloat.h                  # Float mapping utility header
│
└── 📸 docs/                                # Documentation assets
    └── images/                             # Real visuals and diagrams
        ├── namo_banner.jpg
        ├── prototype_side.png
        ├── prototype_top.png
        ├── prototype_angle.png
        ├── cad_model_1.png
        ├── cad_model_2.png
        ├── cad_model_3.png
        └── court_mapping.png
```

---

## 🚀 Quick Start

### Prerequisites
- **Arduino IDE** (for uploading Mega firmware).
- **ROS installation** (ROS Noetic for Ubuntu 20.04 or ROS 2 Humble for Ubuntu 22.04).
- Respective libraries installed on Arduino: `ros_lib` and motor drivers.

### 1. Upload Arduino Mega Firmware
1. Open [`namo_motor_driver.ino`](src/firmwares/namo_motor_driver/namo_motor_driver.ino) in Arduino IDE.
2. Select **Arduino Mega 2560** in Board options.
3. Verify `MapFloat.h` is present in the same directory.
4. Upload the code.

### 2. Launch ROS Serial Communication Node
On the Jetson Nano, launch `rosserial` to link serial messages to ROS topics:
```bash
rosrun rosserial_python serial_node.py _port:=/dev/ttyACM0 _baud:=9600
```

### 3. Send Locomotion Command (Locally or Remote via LoRa)
Open a new terminal and publish a Twist message to coordinate movements:
```bash
rostopic pub /cmd_vel geometry_msgs/Twist "{linear: {x: 0.2, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.1}}"
```

---

## 🔌 Circuit & Wiring

### Arduino Mega Pin Configuration

| Arduino Mega Pin | Component Interface | Connection Detail |
|:---:|:---|:---|
| **Pin 16 (TX2)** | RMCS-2303 Motor Driver RX | Serial speed control |
| **Pin 17 (RX2)** | RMCS-2303 Motor Driver TX | Serial encoder feedback |
| **Serial USB** | Jetson Nano USB Port | ROS node connection |
| **VIN** | Buck Converter output (7.4V) | Primary power |

---

## 🎬 Demo Video

Watch NAMO executing autonomous navigation and real-time mapping tests on YouTube:

<div align="center">

[![NAMO Demo Video](https://img.youtube.com/vi/MPHP1elkcBY/hqdefault.jpg)](https://www.youtube.com/watch?v=MPHP1elkcBY)

*▶️ Click to watch the full system demonstration on YouTube*

</div>

---

## 🤝 Contributing

Contributions are welcome! Please fork the repository, make changes in a feature branch, and open a Pull Request.

---

## 👨‍💻 Author

This repository was created and is maintained by:
* **Harsh Yadav** — Team Lead & Robotics Engineer

---

## 📄 License

This project is licensed under the [MIT License](LICENSE).
