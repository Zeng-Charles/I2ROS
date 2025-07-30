
# Decision Maker - ROS Node

This ROS node implements a basic decision-making module for an autonomous vehicle. It determines the appropriate behavior state (such as STOP, DRIVE, etc.) based on the status of a traffic light and the distance to a front vehicle.

## Project Structure

```
decision_maker/
├── decision_node.py               # Main logic for decision-making
├── decision_maker.launch          # Launch file to run the node
├── msg/
│   ├── BehaviorCommand.msg        # (Optional) placeholder for publishing behavior commands
│   ├── FrontVehicleStatus.msg     # Custom message for front vehicle distance and detection
│   └── TrafficLightStatus.msg     # Custom message for traffic light state and distance
├── test_front_vehicle.py          # Test publisher for front vehicle simulation
└── test_light_publisher.py        # Test publisher for traffic light simulation
```

## Node Description

### `decision_node.py`

The node subscribes to:

- `/front_vehicle/status` (`FrontVehicleStatus.msg`)
- `/traffic_light/status` (`TrafficLightStatus.msg`)

It publishes:

- `/behavior_state` (`std_msgs/UInt8`) — representing the current behavior state as an integer enum.

### Behavior States (`State` enum):

- `IDLE = 0`
- `DRIVE = 1`
- `STOP = 2`
- `SLOW_DOWN = 3`
- `EMERGENCY_BRAKE = 4`

## Mock Custom Message Definitions

### `TrafficLightStatus.msg`

```msg
bool is_red_light
float32 distance_to_light
```

### `FrontVehicleStatus.msg`

```msg
bool front_vehicle_detected
float32 distance_to_vehicle
```

## How to Run

1. Launch the decision node:




## Running Instructions

### Step 1: Build the workspace
```bash
<<<<<<< HEAD
rosrun decision_maker test_front_vehicle.py
rosrun decision_maker test_light_publisher.py
```

## Dependencies

- ROS (tested on ROS Noetic)
- `std_msgs`
- Custom messages in `decision_maker/msg`

Make sure to build the workspace with message generation:

```bash
catkin_make
source devel/setup.bash
```

cd ~/catkin_ws
catkin build
source devel/setup.bash
```

### Step 2: Start ROS master
```bash
roscore
```

# Planning Module

## 🏗️ System Architecture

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
