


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
