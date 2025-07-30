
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

## 📦 Components Overview

### 1. Waypoint Recorder (`waypoints_recorder.cpp`)
**Purpose**: Offline waypoint collection for route pre-planning

**Key Features**:
- Real-time pose recording from vehicle
- Distance-based waypoint filtering (configurable minimum distance: 5.0m)
- YAML format output for easy configuration
- Automatic waypoint numbering and logging

**Topics**:
- **Subscribe**: `/Unity_ROS_message_Rx/OurCar/CoM/pose` (geometry_msgs/PoseStamped)
- **Output**: `waypoints.yaml` file

**Usage**:
```bash
rosrun planning waypoint_recorder
# Drive the vehicle manually along desired route
# Stop the node to save waypoints automatically
```

### 2. Path Loader (`path_loader.cpp`)
**Purpose**: Load and publish global reference path from waypoint files

**Key Features**:
- YAML waypoint file parsing
- Continuous path publishing at 1Hz
- Configurable waypoint file path

**Topics**:
- **Publish**: `/desired_path` (nav_msgs/Path)

**Parameters**:
- `yaml_file`: Path to waypoints file (default: "waypoints.yaml")

**Usage**:
```bash
rosrun planning path_loader _yaml_file:=waypoints.yaml
```

### 3. Path Planner (`path_planner.cpp`)
**Purpose**: Global path smoothing using spline interpolation

**Key Features**:
- Cubic spline interpolation for smooth paths
- Arc-length parameterization
- Configurable point density (0.5m intervals)
- Real-time path processing

**Topics**:
- **Subscribe**: `/desired_path` (nav_msgs/Path)
- **Publish**: `/global_path` (nav_msgs/Path)

**Algorithm**:
- Computes cumulative arc length along waypoints
- Generates separate splines for X and Y coordinates
- Resamples path with uniform spacing for consistent density

### 4. Local Planner Frenet (`local_planner_frenet.cpp`)
**Purpose**: Real-time local trajectory planning using Frenet coordinate system

**Key Features**:
- **Frenet Coordinate System**: Natural representation for road-following
- **Polynomial Trajectory Generation**: 5th-order polynomials for smooth motion
- **Behavior-Aware Planning**: Adaptive planning based on driving behaviors
- **Multi-Objective Optimization**: Comfort, efficiency, safety, and obstacle avoidance
- **Smooth Trajectory Execution**: Frequency-controlled replanning with continuity
- **Emergency Handling**: Fallback trajectory generation for safety

## 🔧 Configuration Parameters

### Local Planner Parameters
```yaml
# Motion Constraints
dt_: 0.1                    # Time step (s)
max_speed_: 8.5           # Maximum velocity (m/s)
max_accel_: 1.89            # Maximum acceleration (m/s²)
desired_speed: 5.0         # Cruise target speed (m/s)

# Vehicle Dimensions
vehicle_length_: 4.4       # Vehicle length (m)
vehicle_width_: 2.0        # Vehicle width (m)

# Planning Control
planning_frequency_: 5.0    # Replanning frequency (Hz)
max_lateral_deviation_: 1.0 # Emergency replan threshold (m)
max_speed_change_: 3.0      # Speed change threshold (m/s)
smoothing_weight_: 0.3      # Trajectory continuity weight
```

## 🚗 Behavior System

The local planner supports multiple driving behaviors through the `/behavior_command` topic:

| Behavior Code | Description | Planning Strategy |
|---------------|-------------|-------------------|
| 0 | IDLE | Minimal motion, safety-focused |
| 1 | DRIVE | Normal cruise with lane-keeping |
| 2 | STOP | Smooth deceleration to stop |
| 3 | SLOW DOWN | Gradual speed reduction |
| 4 | EMERGENCY BRAKE | Immediate collision avoidance |

Each behavior mode adjusts:
- Target velocity selection
- Lateral movement constraints  
- Planning time horizons
- Cost function weights

## 📡 ROS Topics Interface

### Subscribed Topics
```
/Unity_ROS_message_Rx/OurCar/CoM/pose     # Vehicle position
/Unity_ROS_message_Rx/OurCar/CoM/twist    # Vehicle velocity
/global_path                               # Reference path
/behavior_command                          # Driving behavior mode
/projected_map                             # Local occupancy grid
```

### Published Topics
```
/desired_path                              # Raw waypoint path
/global_path                               # Smoothed reference path
/local_trajectory                          # Optimized trajectory
/local_path                                # Trajectory as path
```

## 🧮 Technical Implementation

### Frenet Coordinate System
- **s**: Distance along reference path (longitudinal)
- **d**: Lateral offset from reference path (positive = right)
- Enables natural separation of longitudinal and lateral motion planning

### Trajectory Generation Process
1. **State Estimation**: Convert current pose to Frenet coordinates
2. **Target Generation**: Create candidate end states based on behavior
3. **Polynomial Solving**: Generate 5th-order polynomial trajectories
4. **Cost Evaluation**: Multi-objective optimization with constraints
5. **Selection**: Choose minimum-cost feasible trajectory
6. **Execution**: Convert back to Cartesian and publish

### Cost Function Components
- **Comfort**: Minimizes acceleration and jerk
- **Efficiency**: Maintains desired speed
- **Safety**: Penalizes lateral deviation
- **Obstacles**: Collision avoidance
- **Smoothing**: Trajectory continuity 

## 🚀 Getting Started

### Launch Sequence
```bash
roslaunch planning planning_demo.launch
```

## 🔍 Monitoring and Debugging

### Visualization in RViz
- Add Path displays for `/desired_path`, `/global_path`, `/local_path`
- Monitor vehicle pose and trajectory execution
- Visualize occupancy grid for obstacle detection

### Key Logs to Monitor
- Waypoint loading confirmation
- Path smoothing statistics  
- Trajectory planning frequency
- Emergency replanning triggers
- Behavior mode changes

## ⚡ Performance Characteristics

- **Planning Frequency**: 5Hz (configurable)
- **Trajectory Horizon**: 1-6 seconds (behavior-dependent)
- **Path Resolution**: 0.5m waypoint spacing
- **Real-time Capable**: Optimized for 20Hz execution loop
- **Memory Efficient**: Minimal dynamic allocation in critical paths

## 🛠️ Advanced Features

### Intelligent Nearest Point Search
- **Progressive Search**: Efficient O(n) complexity with windowing
- **Direction Awareness**: Prevents backward path following
- **Smooth Transitions**: Limited jumping between path segments

### Adaptive Replanning
- **Frequency Control**: Prevents unnecessary computation
- **Emergency Override**: Immediate replanning for safety-critical situations
- **Trajectory Blending**: Smooth transitions between planning cycles

### Robust Fallback System
- **Emergency Trajectories**: Safe stopping when planning fails
- **Constraint Handling**: Automatic constraint relaxation
- **State Recovery**: Graceful handling of edge cases

## 📄 License

This planning module is part of an autonomous driving research project. Please refer to the project's main license file for usage terms.