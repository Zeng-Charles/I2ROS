# Project Overview

This repository contains all ROS 1 nodes, launch files, Unity/Gazebo assets and auxiliary scripts that enable an autonomous vehicle to drive safely along a pre‑defined loop track.

# Getting Started

## Dependencies

To run the project, there are some dependencies needed(Ubuntu 20.04 recommended)
```bash
sudo apt install liboctomap-dev ros-noetic-octomap-msgs ros-noetic-octomap ros-noetic-octomap-server ros-noetic-octomap-rviz-plugins
```

## Run Project

```bash
cd team12
git checkout test
catkin build
source devel/setup.bash
roslaunch planning planning_demo.launch
```

If need, you can monitor the specific control instructions to see control details:
```bash
rostopic echo /behavior_command
```

# Perception Module 

The Perception module is responsible for extracting and processing environmental information from sensors to support downstream modules such as decision making and planning. 

**Node:**   
generate point cloud: `/nodelet1`  
manage nodelet: `/nodelet_manager`  
generate octomap: `/octomap_server`  
recognize: `/recognition`  
**Launchfile:** `simulation.launch` can be independently executed under package `simulation`  

## Output 
**Topic:**   
broadcast camera frame: `/tf` type: `sensor_msgs/PointCloud2`  
generated point cloud: `/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/points` type: `nav_msgs/OccupancyGrid`  
generated octomap: `/perception/octomap/projected_map`, `/octomap_full` type: `octomap_msgs/Octomap`  
state of traffic light:`/traffic_light/state` type: `std_msgs/String`  

# Decision Making Module

This module determines the vehicle’s driving behavior (DRIVE, STOP, IDLE) based on traffic light signals.

**Node:** `/simple_decision_node`  
**Launches automatically with:** `planning_demo.launch`

## Input  
- **Topic:** `/traffic_light/state`  
  **Type:** `std_msgs/String`  
  **Content:** `"red"`, `"green"`, or `"none"`

## Output  
- **Topic:** `/behavior_command`  
  **Type:** `std_msgs/UInt8`  
  **Content:**  
  - `0`: IDLE  
  - `1`: DRIVE  
  - `2`: STOP

## Technical Details  
- Uses counters and thresholds to reduce sensor noise:  
  - `red_threshold = 10`  
  - `green_threshold = 5`  
  - `none_threshold = 100`
- Resets counters after state transition to prevent oscillation

# Planning Module

## System Architecture

The planning module consists of four core components that work together to provide robust path planning capabilities:

```
Waypoint Recorder → waypoints.yaml → Path Loader → Path Planner → Local Planner Frenet
     (Offline)          (Data)        (Global)      (Smoothing)     (Local Planning)
```

### Data Flow
1. **Waypoint Collection**: Manual route recording and storage
2. **Path Loading**: Global path initialization from waypoints
3. **Path Smoothing**: Spline-based path optimization
4. **Local Planning**: Real-time Frenet-based trajectory generation

# Control Module

The Control module implements a **Modular Path Controller (MPC)** that provides robust vehicle control with intelligent behavior integration for autonomous driving.

**Node:** `/mpc_controller_node`

**Package:** `dummy_controller`

**Launches automatically with:** `planning_demo.launch`

## Input
- **Topic:** `/Unity_ROS_message_Rx/OurCar/CoM/pose`
**Type:** `geometry_msgs/PoseStamped`
**Content:** Vehicle position and orientation

- **Topic:** `/Unity_ROS_message_Rx/OurCar/CoM/twist`
**Type:** `geometry_msgs/TwistStamped`
**Content:** Vehicle velocity and angular rate

- **Topic:** `/local_trajectory`
**Type:** `planning/trajectory`
**Content:** Reference trajectory from local planner

- **Topic:** `/behavior_command`
**Type:** `std_msgs/UInt8`
**Content:** Behavior state from decision module (IDLE, DRIVE, STOP, etc.)

## Output
- **Topic:** `/car_command`
**Type:** `simulation/VehicleControl`
**Content:** Throttle, brake, and steering commands for vehicle control

- **Topic:** `/mpc_ref_traj`
**Type:** `nav_msgs/Path`
**Content:** Predicted trajectory for visualization

## Technical Details
- Features dual-algorithm architecture: PID mode (default) and optional MPC mode
- Integrates with behavior planning for traffic light compliance and emergency braking
- Implements multi-range turn detection and physics-based speed planning
- Includes cross-platform performance adaptation and anti-oscillation control
- Provides real-time monitoring and comprehensive safety features

**For detailed technical specifications, configuration parameters, and debugging instructions, see the complete documentation in the `dummy_controller` package README.**