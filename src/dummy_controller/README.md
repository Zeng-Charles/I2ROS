# Modular Path Controller (MPC)
## Advanced Autonomous Vehicle Control with Behavior Integration

[![Build Status](https://img.shields.io/badge/build-passing-brightgreen.svg)](https://gitlab.lrz.de/i2ros_team12/team12)
[![ROS Version](https://img.shields.io/badge/ROS-Noetic-blue.svg)](http://wiki.ros.org/noetic)
[![License](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)
[![Algorithm](https://img.shields.io/badge/Algorithm-PID%2BMPC-orange.svg)](https://en.wikipedia.org/wiki/Model_predictive_control)

---

## Overview

The **Modular Path Controller (MPC)** is a robust, production-ready autonomous vehicle control system developed by **Team 12** for the TUM *Introduction to ROS* course (Summer 2025). This controller integrates advanced trajectory tracking with intelligent behavior planning to handle complex autonomous driving scenarios.

### Key Features

- **Intelligent Behavior Integration**: Full support for traffic light detection, emergency braking, and yielding maneuvers
- **Dual Algorithm Architecture**: Seamless switching between optimized PID and Model Predictive Control
- **Advanced Path Analysis**: Multi-range turn detection with predictive speed planning
- **High Performance**: Cross-platform compatibility with adaptive performance tuning
- **Safety-First Design**: Multiple layers of collision avoidance and emergency handling
- **Real-time Monitoring**: Comprehensive logging and RViz visualization

### Supported Behaviors

| Behavior Code | Name | Description | Controller Response |
|---------------|------|-------------|-------------------|
| `0` | **IDLE** | Vehicle initialization/parked | Complete stop with parking brake |
| `1` | **DRIVE** | Normal driving mode | Full speed trajectory tracking |
| `2` | **STOP** | Red light/obstacle stop | Immediate braking with 2s hold |
| `3` | **SLOW_DOWN** | Following distance control | Reduced speed maintenance |
| `4` | **EMERGENCY_BRAKE** | Critical safety stop | Maximum deceleration |
| `5` | **YIELD** | Traffic yielding maneuver | Conservative speed with smooth steering |

---

## System Requirements

- **Ubuntu 20.04**
- **ROS Noetic**
- **C++17 Compiler**
- `libeigen3-dev`
- *(Optional)* `osqp`, `osqp-eigen`
- Unity Simulator

---

## Package Structure

```bash
dummy_controller/
├── include/dummy_controller/
│   └── mpc_controller.h              # Algorithm interface & utilities
├── src/
│   ├── mpc_controller.cpp            # MPC implementation (optional)
│   ├── mpc_controller_node.cpp       # Main controller node
│   └── pidController.cpp             # Test PID controller version
├── config/
│   └── mpc_params.yaml              # Tunable parameters
├── launch/
│   ├── mpc_controller.launch        # Main launch file
│   └── rviz.launch                  # RViz visualization launcher
├── rviz/
│   └── mpc_rviz_config.rviz        # Visualization configuration
├── package.xml
├── CMakeLists.txt
└── README.md
```

---

## ROS Interface

### Node: `/mpc_controller_node`

**Core Functionality**: Trajectory tracking with behavior-aware control

### Subscribed Topics

| Topic | Type | Frequency | Description |
|-------|------|-----------|-------------|
| `/Unity_ROS_message_Rx/OurCar/CoM/pose` | `geometry_msgs/PoseStamped` | 50Hz | Vehicle position & orientation |
| `/Unity_ROS_message_Rx/OurCar/CoM/twist` | `geometry_msgs/TwistStamped` | 50Hz | Vehicle velocity & angular rate |
| `/local_trajectory` | `planning/trajectory` | 10Hz | Reference path from planner |
| **`/behavior_command`** | `std_msgs/UInt8` | 20Hz | **Behavior state from decision module** |

### Published Topics

| Topic | Type | Frequency | Description |
|-------|------|-----------|-------------|
| `/car_command` | `simulation/VehicleControl` | 50Hz | Throttle, brake, steering commands |
| `/mpc_ref_traj` | `nav_msgs/Path` | 10Hz | Predicted trajectory for visualization |

### Parameters

| Parameter | Default | Range | Description |
|-----------|---------|-------|-------------|
| `~N` | `8` | 5-20 | Prediction horizon length |
| `~dt` | `0.02` | 0.01-0.05 | Control time step (50Hz recommended) |
| `~max_speed` | `6.0` | 1.0-10.0 | Maximum vehicle speed (m/s) |
| `~adaptive_mode` | `true` | - | Enable performance-based adaptation |

---

## Installation & Build

### Quick Start

```bash
# Clone the repository
cd ~/catkin_ws/src
git clone https://gitlab.lrz.de/i2ros_team12/team12.git

# Install dependencies
rosdep install --from-paths . --ignore-src -r -y

# Build the package
cd ~/catkin_ws
catkin build

# Source the workspace
source devel/setup.bash
```

### Development Build

```bash
# Debug build with verbose output
catkin build -DCMAKE_BUILD_TYPE=Debug

# Release build for performance
catkin build -DCMAKE_BUILD_TYPE=Release
```

---

## Usage

### Launch Instructions

**Full System Launch (Recommended):**
```bash
# Launch complete autonomous driving stack
roslaunch planning planning_demo.launch
```

**Controller Only (Testing):**
```bash
# Launch controller node only
roslaunch dummy_controller mpc_controller.launch
```

### Monitoring & Visualization

**RViz Visualization:**
```bash
# Open pre-configured RViz
rosrun rviz rviz -d $(rospack find dummy_controller)/rviz/mpc_rviz_config.rviz
```

**Runtime Monitoring:**
```bash
# Monitor control commands
rostopic echo /car_command

# Monitor behavior states
rostopic echo /behavior_command

# Check controller performance
rostopic hz /car_command
```

### Debugging

**Behavior System Diagnostics:**
```bash
# Check behavior message flow
rostopic list | grep behavior
rostopic info /behavior_command

# Manual behavior testing
rostopic pub /behavior_command std_msgs/UInt8 "data: 2"  # STOP
rostopic pub /behavior_command std_msgs/UInt8 "data: 1"  # DRIVE
```

**Performance Analysis:**
```bash
# Monitor system performance
rostopic hz /car_command /behavior_command /local_trajectory
```

---

## Algorithm Architecture

### Control Modes

| Feature | PID Mode | MPC Mode |
|---------|----------|----------|
| **Multi-Range Turn Detection** | ✅ | ✅ |
| **Anti-Oscillation Control** | ✅ | ✅ |
| **Behavior Integration** | ✅ | ✅ |
| **Quadratic Optimization** | ❌ | ✅ |
| **Predictive Constraints** | ❌ | ✅ |
| **Cross-Platform Stability** | ✅ | ⚠️ |

> **Note**: MPC mode is automatically enabled if OSQP dependencies are detected during build. PID mode is recommended for production deployment due to superior reliability.

### Safety Features

- **Emergency Behavior Override**: Immediate response to STOP/EMERGENCY_BRAKE signals
- **Physics-Based Speed Limits**: Automatic speed reduction based on path curvature
- **Cross-Track Error Correction**: Robust path following with drift compensation
- **Performance Adaptation**: Automatic parameter tuning for different hardware configurations

---

## Configuration

### Parameter Tuning

Example `config/mpc_params.yaml`:
```yaml
# Control Parameters
mpc_controller:
  # Prediction horizon
  N: 8
  dt: 0.02
  
  # Speed limits (m/s)
  max_speed: 6.0
  straight_speed: 2.5
  turn_speed: 0.6
  emergency_speed: 0.4
  
  # PID Gains - Speed Control
  speed_pid:
    kp: 2.0
    ki: 0.2
    kd: 0.05
  
  # PID Gains - Steering Control  
  steer_pid:
    kp: 3.5
    ki: 0.1
    kd: 0.15
  
  # Turn Detection Thresholds
  detection:
    immediate_threshold: 0.08  # 0-5m range
    short_threshold: 0.06      # 5-15m range
    medium_threshold: 0.04     # 15-30m range
    long_threshold: 0.03       # 30-50m range
```

### Runtime Reconfiguration

```bash
# Dynamically adjust parameters
rosparam set /mpc_controller_node/max_speed 4.0
rosparam set /mpc_controller_node/adaptive_mode false
```

---

## Testing & Validation

### Unit Tests

```bash
# Run controller tests
rostest dummy_controller controller_tests.test

# Performance benchmarking
rosrun dummy_controller performance_test
```

### Scenario Testing

**Red Light Compliance:**
```bash
# Test emergency stop
rostopic pub /behavior_command std_msgs/UInt8 "data: 2"
# Expect: Immediate braking, Brake=1.0, Throttle=0.0
```

**Curve Handling:**
```bash
# Monitor turn detection
rostopic echo /mpc_ref_traj
# Expect: Speed reduction before curves
```

**Performance Validation:**
```bash
# Check control frequency
rostopic hz /car_command
# Expect: ~50Hz ±5%
```

---

### Support Checklist

- [ ] All required ROS topics are publishing
- [ ] Behavior messages are being received
- [ ] Control commands are non-zero
- [ ] System performance is >20Hz
- [ ] No compilation errors or warnings

---

## Development Team

**Lead Developer:**
- **Jizhou Cheng** - jizhou.cheng@tum.de

---

## Repository

**GitLab Repository**: [gitlab.lrz.de/i2ros_team12/team12](https://gitlab.lrz.de/i2ros_team12/team12)

---

*Last Updated: July 2025 | Version 2.1.0 | Team 12 @ TUM*