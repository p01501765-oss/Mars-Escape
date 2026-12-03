# Gazebo Classic → Gazebo Fortress Migration

## Why We Switched

We migrated from **Gazebo Classic 11** to **Gazebo Fortress (Ignition)** to fix physics issues with the quadruped robot simulation.

### Problems with Gazebo Classic

1. **Spawn Joint Position Mismatch** - Robot always spawned with joints=0 (straight legs), ignoring `initial_value` settings
2. **Manual PID Tuning Required** - `gazebo_ros2_control` needs manual PID gains for every joint
3. **Violent Jerks on Startup** - When controllers sent bent-leg positions, the PID fought physics causing jumping/flipping
4. **Difficult to Tune** - Balancing spawn height, damping, friction, and PIDs was frustrating

### Benefits of Gazebo Fortress

1. **Built-in Position Control** - `gz_ros2_control` handles joint control internally (no PIDs needed)
2. **Smoother Physics** - DART physics engine provides more stable joint behavior  
3. **Cleaner Sensor System** - Ignition sensors are more consistent
4. **Same Values as Reference** - Can use identical damping/friction as go2_ros2_sim (damping=0.01, friction=0.2)

## Changes Made

| Component | Classic | Fortress |
|-----------|---------|----------|
| Simulator | `gazebo_ros` | `ros_gz_sim` |
| Control Plugin | `gazebo_ros2_control` | `gz_ros2_control` |
| Hardware Interface | `gazebo_ros2_control/GazeboSystem` | `gz_ros2_control/GazeboSimSystem` |
| World Format | `.world` (SDF 1.6) | `.sdf` (SDF 1.8) |
| Bridge | Not needed | `ros_gz_bridge` (clock, IMU, lidar) |
| PIDs | Required in yaml | Not needed |

## Installation

```bash
sudo apt install ros-humble-ros-gz ros-humble-gz-ros2-control ros-humble-ros-gz-sim ros-humble-ros-gz-bridge
```

## Launch

```bash
ros2 launch quadx_gazebo gazebo.launch.py
```
