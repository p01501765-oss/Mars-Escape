# quadx_locomotion Package Documentation

> **Complete reference for position control and locomotion behaviors.**

## Package Overview

| Property | Value |
|----------|-------|
| **Package Name** | `quadx_locomotion` |
| **Version** | 1.0.0 |
| **Build Type** | ament_python |
| **Language** | Python 3 |

The `quadx_locomotion` package provides position control for the QuadX quadruped robot, enabling smooth transitions between predefined poses.

---

## Package Structure

```
quadx_locomotion/
├── package.xml                     # Package manifest
├── setup.py                        # Python build config
├── setup.cfg                       # Entry points config
├── resource/quadx_locomotion       # Ament resource marker
├── launch/
│   └── position_control.launch.py  # Main launch file
└── quadx_locomotion/               # Python module
    ├── __init__.py                 # Package exports
    ├── poses.py                    # Pose definitions
    ├── trajectory_utils.py         # Trajectory helpers
    ├── position_controller.py      # Main controller node
    └── pose_command.py             # CLI tool
```

---

## Quick Start

### 1. Build the Package
```bash
cd /home/sai/ros_ws/quadx
colcon build --packages-select quadx_locomotion
source install/setup.bash
```

### 2. Launch Gazebo with Controller
```bash
ros2 launch quadx_locomotion position_control.launch.py
```

### 3. Command Poses
```bash
# Using CLI tool
ros2 run quadx_locomotion pose_command stand
ros2 run quadx_locomotion pose_command sit
ros2 run quadx_locomotion pose_command crouch

# Using services
ros2 service call /position_controller/go_to_stand std_srvs/srv/Trigger
ros2 service call /position_controller/go_to_sit std_srvs/srv/Trigger
ros2 service call /position_controller/go_to_crouch std_srvs/srv/Trigger
```

---

## Available Poses

| Pose | Description | Hip | Thigh | Calf |
|------|-------------|-----|-------|------|
| **zero** | Neutral position, minimum calf bend | 0.0 | 0.0 | -0.84 |
| **stand** | Standing, legs extended | 0.0 | 0.8 | -1.6 |
| **sit** | Front legs forward, rear tucked | 0.0 | 0.4/-1.5 | -0.9/-2.5 |
| **crouch** | Low crouch, all bent | 0.0 | 1.2 | -2.4 |
| **stretch** | Front low, rear high | 0.0 | 0.3/1.4 | -1.0/-2.2 |
| **wide_stance** | Legs spread outward | ±0.3 | 0.8 | -1.6 |
| **narrow_stance** | Legs closer together | ∓0.3 | 0.8 | -1.6 |

> **Note:** Joint values in radians. sit/stretch have different front/rear values.

---

## Nodes

### position_controller

**Executable:** `ros2 run quadx_locomotion position_controller`

The main position controller node that manages robot poses.

#### Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `default_duration` | float | 2.0 | Default pose transition time (seconds) |
| `publish_rate` | float | 10.0 | Internal update rate (Hz) |
| `initial_pose` | string | "crouch" | Pose to assume on startup |

#### Published Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/set_joint_trajectory` | trajectory_msgs/JointTrajectory | Commands to Gazebo |

#### Subscribed Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/joint_states` | sensor_msgs/JointState | Current joint feedback |

#### Services

| Service | Type | Description |
|---------|------|-------------|
| `~/go_to_stand` | std_srvs/Trigger | Move to stand pose |
| `~/go_to_sit` | std_srvs/Trigger | Move to sit pose |
| `~/go_to_crouch` | std_srvs/Trigger | Move to crouch pose |
| `~/list_poses` | std_srvs/Trigger | List available poses |

#### Behavior
1. On startup, waits 3 seconds for Gazebo to initialize
2. Sends robot to `crouch` pose (safe starting position)
3. If `initial_pose` is different, transitions to that pose
4. Listens for service calls to change poses

---

### pose_command

**Executable:** `ros2 run quadx_locomotion pose_command <pose> [duration]`

Simple CLI tool for quick pose commands.

#### Usage Examples

```bash
# Go to stand pose (2 second transition)
ros2 run quadx_locomotion pose_command stand

# Go to sit with 3 second transition
ros2 run quadx_locomotion pose_command sit 3.0

# List all available poses
ros2 run quadx_locomotion pose_command --list
```

#### Arguments

| Argument | Required | Description |
|----------|----------|-------------|
| `pose` | Yes | Pose name (stand, sit, crouch, etc.) or `--list` |
| `duration` | No | Transition time in seconds (default: 2.0) |

---

## Launch Files

### position_control.launch.py

**Usage:**
```bash
ros2 launch quadx_locomotion position_control.launch.py
ros2 launch quadx_locomotion position_control.launch.py initial_pose:=stand
```

#### Arguments

| Argument | Default | Description |
|----------|---------|-------------|
| `use_sim_time` | `true` | Use Gazebo clock |
| `initial_pose` | `crouch` | Pose after startup |
| `default_duration` | `2.0` | Default transition time |

#### What It Launches

1. **Gazebo simulation** (from quadx_description)
2. **Position controller node** (from this package)

---

## Python API

### poses.py

```python
from quadx_locomotion.poses import (
    JOINT_NAMES,      # List of 12 joint names
    STAND,            # QuadXPose for standing
    SIT,              # QuadXPose for sitting
    CROUCH,           # QuadXPose for crouching
    get_pose_by_name, # Get pose by string name
    list_poses,       # Get list of pose names
    clamp_to_limits,  # Enforce joint limits
)

# Get a pose
pose = get_pose_by_name('stand')
print(pose.positions)  # [0.0, 0.8, -1.6, ...]

# Get specific leg angles
fr_angles = pose.get_leg('FR')  # [hip, thigh, calf]

# List all poses
print(list_poses())  # ['zero', 'stand', 'sit', ...]
```

### trajectory_utils.py

```python
from quadx_locomotion.trajectory_utils import (
    interpolate_poses,        # Generate smooth trajectory
    create_joint_trajectory,  # Create ROS message
    cosine_interpolate,       # Smooth interpolation
)

# Interpolate between poses
from quadx_locomotion.poses import CROUCH, STAND
trajectory = interpolate_poses(
    start_positions=CROUCH.positions,
    end_positions=STAND.positions,
    duration=2.0,
    frequency=50.0,
    method='cosine'  # or 'linear'
)

# Create ROS message
msg = create_joint_trajectory(
    target_positions=STAND.positions,
    duration=2.0,
    current_positions=current_joints,
    num_points=10
)
```

---

## Trajectory Generation

### Cosine Interpolation

The package uses **cosine interpolation** for smooth motion:

```
position(t) = start + (end - start) * (1 - cos(π * t)) / 2
```

This provides:
- **Smooth acceleration** at the start
- **Smooth deceleration** at the end
- **No jerky transitions**

### Trajectory Flow

```
┌─────────────────────────────────────────────────────────────────┐
│                    TRAJECTORY GENERATION                         │
└─────────────────────────────────────────────────────────────────┘

   Current Pose                      Target Pose
   [0.0, 0.3, -1.0, ...]            [0.0, 0.8, -1.6, ...]
        │                                  │
        └──────────────┬───────────────────┘
                       │
                       ▼
              ┌─────────────────┐
              │ interpolate_poses│
              │  (cosine method) │
              └────────┬────────┘
                       │
                       ▼
              ┌─────────────────┐
              │  10+ waypoints  │
              │   with timing   │
              └────────┬────────┘
                       │
                       ▼
              ┌─────────────────┐
              │ clamp_to_limits │
              │ (safety check)  │
              └────────┬────────┘
                       │
                       ▼
              ┌─────────────────┐
              │ JointTrajectory │
              │    message      │
              └────────┬────────┘
                       │
                       ▼
          /set_joint_trajectory topic
                       │
                       ▼
              ┌─────────────────┐
              │    Gazebo       │
              │ (executes traj) │
              └─────────────────┘
```

---

## Joint Configuration

### Joint Names (in order)

```python
[
    'FR_hip_joint', 'FR_thigh_joint', 'FR_calf_joint',  # Front Right
    'FL_hip_joint', 'FL_thigh_joint', 'FL_calf_joint',  # Front Left
    'RR_hip_joint', 'RR_thigh_joint', 'RR_calf_joint',  # Rear Right
    'RL_hip_joint', 'RL_thigh_joint', 'RL_calf_joint',  # Rear Left
]
```

### Joint Limits

| Joint Type | Min (rad) | Max (rad) | Min (deg) | Max (deg) |
|------------|-----------|-----------|-----------|-----------|
| Hip | -1.0472 | +1.0472 | -60° | +60° |
| Thigh | -1.5708 | +3.4907 | -90° | +200° |
| Calf | -2.7227 | -0.8378 | -156° | -48° |

> **Important:** Calf joints are always negative (bent backward like a real leg).

---

## Dependencies

| Package | Purpose |
|---------|---------|
| rclpy | ROS 2 Python client |
| trajectory_msgs | JointTrajectory message |
| sensor_msgs | JointState message |
| std_srvs | Trigger service |
| builtin_interfaces | Duration message |
| quadx_description | Robot URDF and Gazebo launch |

---

## Extending the Package

### Adding a New Pose

1. Edit `poses.py`:
```python
MY_POSE = QuadXPose(
    name="my_pose",
    positions=[
        0.0, 0.5, -1.2,   # FR
        0.0, 0.5, -1.2,   # FL
        0.0, 0.5, -1.2,   # RR
        0.0, 0.5, -1.2,   # RL
    ],
    description="My custom pose"
)

# Add to registry
POSE_REGISTRY['my_pose'] = MY_POSE
```

2. Update `__init__.py` to export the new pose.

3. Rebuild:
```bash
colcon build --packages-select quadx_locomotion
```

### Adding a New Service

1. Edit `position_controller.py`:
```python
# In __init__:
self.my_srv = self.create_service(
    Trigger, '~/go_to_my_pose', self.my_callback
)

# Add callback:
def my_callback(self, request, response):
    self.go_to_pose_by_name('my_pose')
    response.success = True
    response.message = 'Moving to my pose'
    return response
```

---

## Troubleshooting

### Robot doesn't move
1. Check Gazebo is running: `ros2 topic list | grep joint`
2. Verify topic: `ros2 topic echo /set_joint_trajectory`
3. Check controller is running: `ros2 node list | grep position`

### Robot moves jerkily
1. Increase `num_points` in trajectory generation
2. Use `'cosine'` interpolation method
3. Increase transition duration

### Joint values out of range
The package automatically clamps values to URDF limits via `clamp_to_limits()`.

### Initial pose fails
Gazebo needs time to initialize. The controller waits 3 seconds before sending the initial pose.

---

## Example: Custom Behavior Script

```python
#!/usr/bin/env python3
"""Example: Wave motion behavior"""
import rclpy
import time
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory
from quadx_locomotion.poses import STAND, CROUCH, get_pose_by_name
from quadx_locomotion.trajectory_utils import create_joint_trajectory

class WaveDemo(Node):
    def __init__(self):
        super().__init__('wave_demo')
        self.pub = self.create_publisher(JointTrajectory, '/set_joint_trajectory', 10)
        
    def run_sequence(self):
        poses = ['crouch', 'stand', 'wide_stance', 'stand', 'crouch']
        for pose_name in poses:
            pose = get_pose_by_name(pose_name)
            msg = create_joint_trajectory(pose.positions, duration=1.5)
            self.pub.publish(msg)
            self.get_logger().info(f'Sent: {pose_name}')
            time.sleep(2.0)

def main():
    rclpy.init()
    node = WaveDemo()
    time.sleep(1.0)  # Wait for publisher
    node.run_sequence()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

---

*Documentation generated for quadx_locomotion v1.0.0*
