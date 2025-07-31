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
cd /${catkin_workspace}
catkin build
source devel/setup.bash
roslaunch planning planning_demo.launch
```

If need, you can monitor the specific control instructions to see control details:
```bash
rostopic echo /behavior_command
```

## Decision Making Module

This module determines the vehicle’s driving behavior (DRIVE, STOP, IDLE) based on traffic light signals.

**Node:** `/simple_decision_node`  
**Launches automatically with:** `planning_demo.launch`

### Input  
- **Topic:** `/traffic_light/state`  
  **Type:** `std_msgs/String`  
  **Content:** `"red"`, `"green"`, or `"none"`

### Output  
- **Topic:** `/behavior_command`  
  **Type:** `std_msgs/UInt8`  
  **Content:**  
  - `0`: IDLE  
  - `1`: DRIVE  
  - `2`: STOP

### Technical Details  
- Uses counters and thresholds to reduce sensor noise:  
  - `red_threshold = 10`  
  - `green_threshold = 5`  
  - `none_threshold = 100`
- Resets counters after state transition to prevent oscillation
