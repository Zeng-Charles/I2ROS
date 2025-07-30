# 🚗 Modular Path Controller (MPC)
## Intelligent Algorithm Selection for Autonomous Vehicle Control

[![Build Status](https://img.shields.io/badge/build-passing-brightgreen.svg)](https://gitlab.lrz.de/i2ros_team12/team12)
[![ROS Version](https://img.shields.io/badge/ROS-Noetic-blue.svg)](http://wiki.ros.org/noetic)
[![License](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)

---

## 🧠 Overview

The **Modular Path Controller (MPC)** is a robust and adaptive vehicle control system developed by **Jizhou Cheng**, focusing on intelligent vehicle control in trajectory tracking. It is developed for the TUM *Introduction to ROS* project (Summer 2025).

### ✨ Features
- 🧠 Intelligent switching between PID and MPC control
- 🌀 Multi-layer curvature-based turn detection
- 📉 Physics-informed speed profiling and safety logic
- 🛑 Anti-oscillation PID steering control
- 📊 Real-time RViz visualization

---

## 📦 System Requirements

- **Ubuntu 20.04**
- **ROS Noetic**
- **C++17 Compiler**
- `libeigen3-dev`
- *(Optional)* `osqp`, `osqp-eigen`
- Unity Simulator

---

## 📁 Package Structure

```bash
dummy_controller/
├── include/dummy_controller/
│   └── mpc_controller.h
├── src/
│   ├── mpc_controller.cpp
│   └── mpc_controller_node.cpp
├── config/
│   └── mpc_params.yaml
├── launch/
│   └── mpc_controller.launch
├── rviz/
│   └── mpc_rviz_config.rviz
├── package.xml
└── README.md
```

---

## 📡 ROS Node & Topics

### Node: `/mpc_controller_node`

### Subscribed Topics

| Topic | Message Type | Description |
|-------|--------------|-------------|
| `/Unity_ROS_message_Rx/OurCar/CoM/pose` | `geometry_msgs/PoseStamped` | Vehicle pose |
| `/Unity_ROS_message_Rx/OurCar/CoM/twist` | `geometry_msgs/TwistStamped` | Vehicle velocity |
| `/local_trajectory` | `planning/trajectory` | Reference trajectory |
| `/behavior_code` | `std_msgs/UInt8` | Behavior mode flag (optional) |

### Published Topics

| Topic | Message Type | Description |
|-------|--------------|-------------|
| `/car_command` | `simulation/VehicleControl` | Final control command |
| `/mpc_ref_traj` | `nav_msgs/Path` | Predicted path for RViz |

---

## ⚙️ Configuration

Loaded via launch file:

```xml
<rosparam file="$(find dummy_controller)/config/mpc_params.yaml" command="load"/>
<node pkg="dummy_controller" type="mpc_controller_node" name="mpc_controller_node" output="screen"/>
```

### Example Parameters

```yaml
mpc:
  N: 8
  dt: 0.05
  Q: [30, 0, 0, 0, 0, 30, 0, 0, 0, 0, 1, 0, 0, 0, 0, 25]
  R: [50, 0, 0, 15]
```

---

## 🚀 Launch Instructions

### 🔹 Main Integration Launch

```bash
roslaunch planning planning_demo.launch
```

### 🔸 Local Testing

```bash
roslaunch dummy_controller mpc_controller.launch
roslaunch dummy_controller rviz.launch
```

---

## 🎮 Visualization (RViz)

Open RViz with the preset config:

```bash
rosrun rviz rviz -d $(rospack find dummy_controller)/rviz/mpc_rviz_config.rviz
```

Visualized Topics:
- `/local_trajectory`
- `/mpc_ref_traj`
- `/Unity_ROS_message_Rx/OurCar/CoM/pose`

---

## ⚖️ Control Modes

| Feature | PID Mode | MPC Mode |
|---------|----------|----------|
| Turn Detection | ✅ | ✅ |
| Anti-Oscillation | ✅ | ✅ |
| MPC Optimization | ❌ | ✅ |
| Physics Constraints | ✅ | ✅ |

MPC mode is auto-enabled if OSQP is available at build time.

---

## ✅ Testing

```bash
rostopic echo /car_command
```

Look for non-zero throttle / steering output.

---

## 👤 Author

- **Jizhou Cheng**  
  *Vehicle Control Lead*  
  📧 jizhou.cheng@tum.de

---

## 📘 License

MIT License — for educational use under the TUM AAS 2025 ROS course.

---

## 🔗 Repository

🔗 **GitLab Repository**: [gitlab.lrz.de/i2ros_team12/team12](https://gitlab.lrz.de/i2ros_team12/team12)

---

## 🙏 Acknowledgements

- Unity Simulator by TUM AAS  
- OSQP + OsqpEigen  
- ROS Community