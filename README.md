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