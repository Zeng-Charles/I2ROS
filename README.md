
# Controller Module - ROS Autonomous Driving Project

This repository contains the **MPC-based controller node** developed as part of the team project for the TUM "Introduction to ROS" course.

## Project Structure

```bash
project/
├── src/
│   └── dummy_controller/
│       ├── include/dummy_controller/
│       │   └── mpc_controller.h        # MPC controller class (header)
│       ├── src/
│       │   ├── mpc_controller.cpp      # MPC controller class implementation
│       │   └── mpc_controller_node.cpp # ROS node entry point
│       ├── CMakeLists.txt
│       └── package.xml
├── .gitignore
├── README.md
```

## System Requirements

- Ubuntu 20.04
- ROS Noetic
- Catkin Tools
- Eigen3 (via system package `libeigen3-dev`)
- OSQP v0.6.2 (compiled manually from source, see below)
- osqp-eigen (included in `src/`, must be compiled manually)
- `simulation/VehicleControl` message (provided in this repo)

## Third-Party Dependencies

### 1. [OSQP v0.6.2](https://github.com/osqp/osqp)
- Location: `src/osqp/`
- Purpose: Core QP solver used by the MPC
- Installed manually from source and system-wide using CMake.
- Setup:

```bash
cd src/osqp
git checkout v0.6.2
git submodule update --init --recursive
mkdir build && cd build
cmake ..
make -j4
sudo make install
```

> ✅ Make sure your system CMake version is >= 3.18 (Ubuntu 20.04 default is 3.16). If needed, upgrade it using a PPA or from source.

### 2. [osqp-eigen](https://github.com/robotology/osqp-eigen)
- Location: `src/osqp-eigen/`
- Purpose: C++ wrapper that integrates OSQP with Eigen matrix types
- Setup:

```bash
cd src/osqp-eigen
mkdir build && cd build
cmake ..
make
sudo make install
```

### 3. libsocket (used internally by simulation bridge)
- Location: auto-downloaded when building the `simulation` package
- Purpose: TCP-based communication bridge to Unity simulator
- Setup: **No manual action needed**. It builds automatically when building the simulation.

---

## Controller Node Overview

### Node Name:
```bash
/mpc_controller_node
```

### Core Functionality:
This node implements a **linear Model Predictive Controller (MPC)** to track a time-varying trajectory received from a planner. The controller computes optimal throttle, brake, and steering commands under dynamic constraints and sends them to the simulator.

## Subscribed Topics

| Topic Name               | Message Type               | Description                                  |
|--------------------------|----------------------------|----------------------------------------------|
| `/ins/pose`              | `geometry_msgs/PoseStamped`| Current vehicle pose from INS                |
| `/local_replanned_path` | `nav_msgs/Path`            | Reference trajectory (from trajectory planner) |

## Published Topics

| Topic Name     | Message Type              | Description                                   |
|----------------|---------------------------|-----------------------------------------------|
| `/command_vel` | `simulation/VehicleControl` | Vehicle control command (throttle, brake, steering) |

## Parameters

All internal parameters (horizon `N`, timestep `dt`, max acceleration, steering rate, etc.) are currently defined in `mpc_controller.cpp`. These will later be moved to a ROS parameter file.

---

## How to Run the Controller

1. **Start the simulator and bridge:**
```bash
roslaunch simulation simulation.launch
```

2. **Launch the controller node (from catkin workspace root):**
```bash
rosrun dummy_controller mpc_controller_node
```

> Make sure your workspace is compiled first:
```bash
catkin build
```

3. **Expected behavior:**
   - The vehicle follows the reference trajectory sent by the planner.
   - `/command_vel` is published with optimized control inputs.

---

## Example: Installing OSQP from source (Ubuntu 20.04)

```bash
cd ~/your_catkin_ws/src
git clone https://github.com/osqp/osqp.git
cd osqp
git checkout v0.6.2
git submodule update --init --recursive
mkdir build && cd build
cmake ..
make -j4
sudo make install
```

If CMake throws version errors, update CMake (Ubuntu 20.04 defaults to 3.16).

---

## Integration Points (For Teammates)

| Component           | Role                                 | Expected Action                                      |
|--------------------|--------------------------------------|------------------------------------------------------|
| Trajectory Planner | Publishes `nav_msgs/Path`            | Topic: `/local_replanned_path`                      |
| Localization       | Publishes `geometry_msgs/PoseStamped`| Topic: `/ins/pose`                                   |
| Visualization      | Optional RViz integration             | Can display path + predicted command in RViz         |

---

## Debugging Tips

- Check if you receive pose and trajectory:  
  `rostopic echo /ins/pose`  
  `rostopic echo /local_replanned_path`

- Check control output:  
  `rostopic echo /command_vel`

- For testing without planner:  
  Modify `mpc_controller_node.cpp` to publish test trajectories internally.

---

## Author and Module Responsibility

| Name          | Responsibility                        |
|---------------|----------------------------------------|
| Jizhou Cheng  | MPC controller design and implementation |

Please contact me if there are integration or parameter issues.

---

## License & Attribution

This package is developed for academic purposes at Technical University of Munich (TUM), Summer 2025.  
External libraries (e.g., OSQP, osqp-eigen) are included under their respective open-source licenses.

>>>>>>> controller
