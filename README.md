
# Perception

This part contains three tasks:
    Coordinate Frame Build-up
    Occupancy MapGeneration
    Traffic Light Recognition

To run the project, we need to install some dependencies(Ubuntu 20.04 Recommended)
```bash
sudo apt install liboctomap-dev ros-noetic-octomap-msgs ros-noetic-octomap ros-noetic-octomap-server ros-noetic-octomap-rviz-plugins
```

The maintenance for some software packages has expired, so I just clone the source code into /src folder 

Now we build the package:
```bash
cd /{catkin_workspace}
catkin build
source devel/setup.bash
roslaunch simulation simulation.launch
```
