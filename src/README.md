# MPC Controller - ROS Autonomous Driving Project

Tested on: Ubuntu 20.04, ROS Noetic, Catkin Tools, Unity Simulator

This package implements a **Model Predictive Control (MPC)** node for trajectory tracking, developed for the TUM "Introduction to ROS" course, Summer 2025.

Author: Jizhou Cheng  
Component: Vehicle Control (Trajectory Tracking)

---

## Project Structure

```
project/
├── src/
│   └── dummy_controller/
│       ├── include/dummy_controller/
│       │   └── mpc_controller.h         # MPC controller class (header)
│       ├── src/
│       │   ├── mpc_controller.cpp       # MPC controller implementation
│       │   └── mpc_controller_node.cpp  # ROS node entry point
│       ├── config/mpc_params.yaml       # YAML configuration for controller weights
│       ├── launch/mpc_controller.launch # Launch file to start the controller
│       ├── CMakeLists.txt
│       └── package.xml
```

---

## OSQP and OSQP-Eigen Installation Guide (for MPC controller dependency)

To support the MPC controller, you need to install OSQP (an open-source optimizer) and its C++ interface OSQP-Eigen.

### Step 1: Install OSQP (compatible with Ubuntu 20.04)

```bash
cd ~/catkin_ws/src
git clone https://github.com/osqp/osqp.git
cd osqp
git checkout v0.6.2
git submodule update --init --recursive
mkdir build
cd build
cmake ..
make -j4
sudo make install
```

### Step 2: Clone OSQP-Eigen into src/

```bash
cd ~/catkin_ws/src
git clone https://github.com/robotology/osqp-eigen.git
```

### Step 3: Return to workspace root and rebuild

```bash
cd ~/catkin_ws
catkin build
source devel/setup.bash
```

OSQP-Eigen will be automatically recognized by ROS as an independent package, no extra configuration needed.

---

## Node Overview

### Node Name: `/mpc_controller_node`

### Subscribed Topics

| Topic                   | Message Type               | Description               |
|-------------------------|----------------------------|---------------------------|
| `/ins/pose`             | `geometry_msgs/PoseStamped`| Current vehicle pose      |
| `/local_replanned_path`| `nav_msgs/Path`            | Reference trajectory      |

### Published Topics

| Topic         | Message Type                 | Description                    |
|---------------|------------------------------|--------------------------------|
| `/command_vel`| `simulation/VehicleControl`  | Output command (throttle, brake, steering) |
| `/mpc_ref_traj` | `nav_msgs/Path`            | Predicted trajectory (for RViz) |

---

## MPC Parameter Configuration

Parameters are now moved to `config/mpc_params.yaml`, and loaded via rosparam.

```yaml
mpc:
  N: 10
  dt: 0.05
  Q: [1.0, 0.0, 0.0, 0.0, ..., 0.1]  # state weight matrix (row-major 4x4)
  R: [0.05, 0.0, 0.0, 0.02]         # input weight matrix (row-major 2x2)
```

To change:
```bash
gedit config/mpc_params.yaml
catkin build
```

---

## Control Constraints

Limits are enforced inside the `solve()` function:

```cpp
const double max_steer = 0.4;  // [rad/s]
const double max_accel = 3.0;  // [m/s²]
```

---

## Test Mode

Set this in `mpc_controller_node.cpp`:

```cpp
bool test_mode = true;
```

This runs the controller with hardcoded `x0` and simple ref path, even without `/ins/pose` or planning node.

You can verify output using:

```bash
rostopic echo /command_vel
```

---

## Running Instructions

### Step 1: Build the workspace
```bash
cd ~/catkin_ws
catkin build
source devel/setup.bash
```

### Step 2: Start ROS master
```bash
roscore
```

### Step 3: Run simulation (optional if just testing)
```bash
roslaunch simulation simulation.launch
```

### Step 4: Run the controller
```bash
roslaunch dummy_controller mpc_controller.launch
```

---

## Verification Checklist

- [x] `rostopic echo /command_vel` shows nonzero throttle/steering
- [x] `/mpc_ref_traj` appears in RViz
- [x] Controller follows the planning path smoothly
- [x] Changing weights in YAML affects tracking behavior

---

## 📘 License

Academic use only – TUM Introduction to ROS, Summer 2025.