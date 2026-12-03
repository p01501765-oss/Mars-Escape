# Quadruped Robot Control Strategy Guide

> A comprehensive guide to controlling legged robots in ROS 2 and Gazebo.
> Written for the QuadX project development team.

## Table of Contents

1. [Introduction](#introduction)
2. [Control Architecture Options](#control-architecture-options)
3. [Control Modes Deep Dive](#control-modes-deep-dive)
4. [Recommendations for QuadX](#recommendations-for-quadx)
5. [Practical Implementation Guide](#practical-implementation-guide)
6. [Common Pitfalls](#common-pitfalls)
7. [References](#references)

---

## Introduction

Controlling a quadruped robot is more complex than controlling a wheeled robot. While a wheeled robot typically has 2-4 motors with simple velocity control, a quadruped like QuadX has **12 actuated joints** that must work in coordination to:

- Maintain balance
- Generate locomotion gaits
- React to terrain variations
- Handle external disturbances

This guide explores the different approaches to robot control in ROS 2, helping you make informed decisions for the `quadx_locomotion` package.

### QuadX Joint Configuration

```
┌─────────────────────────────────────────────────────────────────┐
│                        QUADX JOINT MAP                         │
├─────────────┬──────────────────┬──────────────────┬────────────┤
│    Leg      │   Hip (X-axis)   │  Thigh (Y-axis)  │ Calf (Y)   │
├─────────────┼──────────────────┼──────────────────┼────────────┤
│ Front Right │ FR_hip_joint     │ FR_thigh_joint   │ FR_calf    │
│ Front Left  │ FL_hip_joint     │ FL_thigh_joint   │ FL_calf    │
│ Rear Right  │ RR_hip_joint     │ RR_thigh_joint   │ RR_calf    │
│ Rear Left   │ RL_hip_joint     │ RL_thigh_joint   │ RL_calf    │
└─────────────┴──────────────────┴──────────────────┴────────────┘

Joint Limits (from URDF):
  Hip:   ±60° (±1.0472 rad)     - Leg abduction/adduction
  Thigh: -90° to 200°           - Forward/backward swing
  Calf:  -156° to -48°          - Knee flexion (always bent)
```

---

## Control Architecture Options

There are two main approaches to controlling robots in ROS 2 + Gazebo:

### Option 1: ros2_control Framework

**What is ros2_control?**

`ros2_control` is ROS 2's standardized framework for robot control. It separates the control stack into clean layers:

```
┌─────────────────────────────────────────────────────────────────┐
│                    YOUR APPLICATION CODE                         │
│         (Motion planning, gait generation, state machines)       │
└─────────────────────────────────────────────────────────────────┘
                              │
                              ▼
┌─────────────────────────────────────────────────────────────────┐
│                    CONTROLLER MANAGER                            │
│     Loads and manages controllers (joint_trajectory, etc.)       │
└─────────────────────────────────────────────────────────────────┘
                              │
                              ▼
┌─────────────────────────────────────────────────────────────────┐
│                    CONTROLLERS                                   │
│  • JointTrajectoryController    • PositionController             │
│  • EffortController             • VelocityController             │
│  • ForwardCommandController     • Custom controllers             │
└─────────────────────────────────────────────────────────────────┘
                              │
                              ▼
┌─────────────────────────────────────────────────────────────────┐
│                  HARDWARE INTERFACE                              │
│         Abstraction layer for actual hardware/simulation         │
└─────────────────────────────────────────────────────────────────┘
                              │
                    ┌─────────┴─────────┐
                    ▼                   ▼
            ┌───────────────┐   ┌───────────────┐
            │   GAZEBO      │   │ REAL HARDWARE │
            │  (Simulation) │   │   (Motors)    │
            └───────────────┘   └───────────────┘
```

**Advantages:**

| Advantage | Why it matters for QuadX |
|-----------|--------------------------|
| **Hardware abstraction** | Write code once, run in simulation AND on real hardware with minimal changes |
| **Standardized interfaces** | Compatible with MoveIt2, Nav2, and other ROS 2 tools |
| **Built-in controllers** | Don't reinvent position/velocity/effort controllers |
| **Clean architecture** | Easier to maintain, test, and scale |
| **Community support** | Lots of examples, tutorials, and help available |

**Disadvantages:**

| Disadvantage | Details |
|--------------|---------|
| **Steeper learning curve** | Need to understand controllers, hardware interfaces, and config files |
| **More configuration** | YAML files, controller spawning, lifecycle management |
| **Gazebo plugin issues** | `gazebo_ros2_control` has known bugs (why it's disabled in QuadX) |
| **Overhead for simple tasks** | Overkill if you just want to send joint commands |

**Key Components:**

```yaml
# Example: ros2_control configuration for QuadX
controller_manager:
  ros__parameters:
    update_rate: 1000  # Hz
    
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster
    
    joint_position_controller:
      type: position_controllers/JointGroupPositionController

joint_position_controller:
  ros__parameters:
    joints:
      - FR_hip_joint
      - FR_thigh_joint
      - FR_calf_joint
      # ... all 12 joints
```

---

### Option 2: Raw Gazebo Plugins (Current QuadX Setup)

**What is this approach?**

Using Gazebo-ROS plugins directly without the ros2_control abstraction layer:

```
┌─────────────────────────────────────────────────────────────────┐
│                    YOUR APPLICATION CODE                         │
│                (Publishes directly to topics)                    │
└─────────────────────────────────────────────────────────────────┘
                              │
                              ▼
┌─────────────────────────────────────────────────────────────────┐
│                    GAZEBO ROS PLUGINS                            │
│  • libgazebo_ros_joint_state_publisher.so  (reads joint states)  │
│  • libgazebo_ros_joint_pose_trajectory.so  (commands joints)     │
└─────────────────────────────────────────────────────────────────┘
                              │
                              ▼
┌─────────────────────────────────────────────────────────────────┐
│                       GAZEBO                                     │
│              (Physics simulation, joint control)                 │
└─────────────────────────────────────────────────────────────────┘
```

**Current QuadX Configuration (from gazebo.xacro):**

```xml
<!-- Publishes joint states to /joint_states -->
<plugin filename="libgazebo_ros_joint_state_publisher.so" name="joint_state_publisher">
    <update_rate>100</update_rate>
    <joint_name>FR_hip_joint</joint_name>
    <!-- ... all 12 joints -->
</plugin>

<!-- Accepts trajectory commands on /set_joint_trajectory -->
<plugin filename="libgazebo_ros_joint_pose_trajectory.so" name="joint_pose_trajectory">
    <update_rate>100</update_rate>
</plugin>
```

**Advantages:**

| Advantage | Why it matters |
|-----------|----------------|
| **Simple to use** | Just publish/subscribe to topics |
| **Quick prototyping** | Get something working fast |
| **Less configuration** | No YAML files, controller managers, etc. |
| **Direct control** | You see exactly what's happening |

**Disadvantages:**

| Disadvantage | Impact |
|--------------|--------|
| **Not portable to hardware** | Gazebo plugins only work in Gazebo |
| **Limited control modes** | Basic position/trajectory control only |
| **No standard interfaces** | Won't work with MoveIt2, etc. |
| **More manual work** | You implement timing, interpolation, safety yourself |

---

### Comparison Summary

```
                  ┌─────────────────────────────────────────────────────┐
                  │         When to use which approach?                  │
                  └─────────────────────────────────────────────────────┘
                  
     Raw Gazebo Plugins                          ros2_control
     ──────────────────                          ────────────
     
     ✓ Learning/prototyping                      ✓ Production code
     ✓ Quick demos                               ✓ Real hardware planned
     ✓ Simulation-only projects                  ✓ Complex control needs
     ✓ Simple position control                   ✓ Torque/effort control
     
     ✗ Not for real hardware                     ✗ More setup required
     ✗ Limited control modes                     ✗ Steeper learning curve
```

---

## Control Modes Deep Dive

Understanding control modes is crucial for legged locomotion. Here's an in-depth look at each:

### Position Control

**Concept:** You command a desired joint angle; the controller drives the motor to that position.

```
┌─────────────────────────────────────────────────────────────────┐
│                    POSITION CONTROL                              │
├─────────────────────────────────────────────────────────────────┤
│                                                                  │
│   Command ──────►  [PID Controller] ──────► Motor               │
│   θ_desired              │                   │                  │
│       ▲                  │                   │                  │
│       │              Error = θ_desired - θ_current               │
│       │                  ▲                   │                  │
│       │                  │                   │                  │
│       │         ┌────────┴────────┐          │                  │
│       │         │  Joint Encoder  │◄─────────┘                  │
│       │         └─────────────────┘                             │
│       │                                                          │
│       └─────────────────── θ_current (feedback)                  │
│                                                                  │
└─────────────────────────────────────────────────────────────────┘
```

**How it works:**
1. You send a target angle (e.g., `FR_thigh_joint = 0.8 rad`)
2. A PID controller computes the error: `error = target - current`
3. The controller outputs a motor command proportional to the error
4. The motor moves until `error ≈ 0`

**Intuition:**
Think of a thermostat. You set a target temperature, and the system automatically heats/cools to maintain it. Position control does the same for joint angles.

**Good for:**
- **Static poses**: Standing, sitting, predefined postures
- **Slow movements**: Careful, deliberate motions
- **Learning**: Understanding robot kinematics

**Bad for:**
- **Dynamic locomotion**: Walking/running (too stiff)
- **Contact tasks**: Pushing against objects (can't control force)
- **Terrain adaptation**: Ground contact is unpredictable

**Code Example (using current QuadX setup):**

```python
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

class StandController(Node):
    def __init__(self):
        super().__init__('stand_controller')
        self.publisher = self.create_publisher(
            JointTrajectory, 
            '/set_joint_trajectory', 
            10
        )
        
    def stand(self):
        msg = JointTrajectory()
        msg.joint_names = [
            'FR_hip_joint', 'FR_thigh_joint', 'FR_calf_joint',
            'FL_hip_joint', 'FL_thigh_joint', 'FL_calf_joint',
            'RR_hip_joint', 'RR_thigh_joint', 'RR_calf_joint',
            'RL_hip_joint', 'RL_thigh_joint', 'RL_calf_joint'
        ]
        
        point = JointTrajectoryPoint()
        # Stand pose: hip neutral, thigh forward, calf bent
        point.positions = [
            0.0, 0.8, -1.6,   # FR
            0.0, 0.8, -1.6,   # FL  
            0.0, 0.8, -1.6,   # RR
            0.0, 0.8, -1.6    # RL
        ]
        point.time_from_start = Duration(sec=2, nanosec=0)
        msg.points.append(point)
        
        self.publisher.publish(msg)
        self.get_logger().info('Stand command sent!')
```

---

### Velocity Control

**Concept:** You command a desired joint velocity; the controller maintains that rotational speed.

```
┌─────────────────────────────────────────────────────────────────┐
│                    VELOCITY CONTROL                              │
├─────────────────────────────────────────────────────────────────┤
│                                                                  │
│   Command ──────►  [PID Controller] ──────► Motor               │
│   ω_desired              │                                      │
│                          │                                      │
│                    Error = ω_desired - ω_current                 │
│                          ▲                                      │
│                          │                                      │
│                 ┌────────┴────────┐                             │
│                 │  Velocity Est.  │◄──── (derivative of θ)      │
│                 └─────────────────┘                             │
│                                                                  │
└─────────────────────────────────────────────────────────────────┘
```

**Good for:**
- Wheels and continuous rotation
- Applications needing speed control over position

**Bad for:**
- **Legged robots**: Legs don't spin continuously!
- Precision positioning

**Why it's rarely used for quadrupeds:**
Legs need to reach specific positions (foot placement), not spin at constant speeds. Velocity control is more natural for wheels.

---

### Effort/Torque Control

**Concept:** You command the force/torque applied by the motor directly. You're responsible for position/velocity.

```
┌─────────────────────────────────────────────────────────────────┐
│                    EFFORT/TORQUE CONTROL                         │
├─────────────────────────────────────────────────────────────────┤
│                                                                  │
│                        YOUR CONTROL ALGORITHM                    │
│                               │                                  │
│    ┌──────────────────────────┼─────────────────────────────┐   │
│    │                          ▼                              │   │
│    │   Position ───► [Your    Torque      ───► Motor        │   │
│    │   Velocity      Controller] Command                     │   │
│    │   Desired           │                                   │   │
│    │                     │                                   │   │
│    │   Feedback ◄────────┴──────────── Sensors              │   │
│    │   (θ, ω, τ)                       (encoders, IMU)       │   │
│    │                                                         │   │
│    └─────────────────────────────────────────────────────────┘   │
│                                                                  │
│    Note: YOU implement the control law, not the system!          │
│                                                                  │
└─────────────────────────────────────────────────────────────────┘
```

**Intuition:**
Imagine driving a car. Position control is like cruise control with GPS (go to this location). Effort control is like directly controlling the gas pedal (apply this much force). You get more direct control but more responsibility.

**Why it matters for quadrupeds:**

1. **Ground contact forces are unpredictable**
   - Position control fights against the ground → jerky. stiff motion
   - Torque control lets you specify "push with X Newtons" → compliant

2. **Dynamic movements need force control**
   - Jumping: Apply large torque briefly
   - Landing: Absorb impact by reducing torque
   - Running: Coordinate push-off forces

3. **Impedance/compliance control**
   - Make legs "soft" by limiting max torque
   - React to unexpected obstacles naturally

**Control Law Examples:**

```python
# Simple PD controller outputting torque
def compute_torque(q_current, q_desired, q_dot, Kp, Kd):
    """
    PD control in torque space
    
    τ = Kp * (q_desired - q_current) - Kd * q_dot
    
    Kp: Position gain (spring-like)
    Kd: Velocity gain (damping)
    """
    position_error = q_desired - q_current
    torque = Kp * position_error - Kd * q_dot
    return torque

# Impedance control (virtual spring-damper)
def impedance_control(q, q_dot, q_eq, K, D):
    """
    Behave like a spring-damper system
    
    τ = K * (q_eq - q) - D * q_dot
    
    K: Virtual stiffness (how strong the spring is)
    D: Virtual damping (how much resistance to motion)
    q_eq: Equilibrium position (rest position)
    """
    return K * (q_eq - q) - D * q_dot
```

**Good for:**
- **Dynamic locomotion**: Walking, running, jumping
- **Contact tasks**: Interacting with the environment
- **Compliance**: Soft, natural movements
- **Advanced control**: Whole-body control, force feedback

**Bad for:**
- **Beginners**: High risk of instability
- **Without tuning**: Can make robot shake violently
- **Simple tasks**: Overkill for standing still

---

### Comparison Table

| Aspect | Position Control | Velocity Control | Effort Control |
|--------|------------------|------------------|----------------|
| **Command** | Joint angle (rad) | Angular velocity (rad/s) | Torque (Nm) |
| **Abstraction** | High | Medium | Low |
| **Complexity** | Low | Low | High |
| **Compliance** | Stiff | Medium | Fully controllable |
| **Ground contact** | Fights ground | N/A | Adapts naturally |
| **Stability** | Very stable | Stable | Can be unstable |
| **Use case** | Poses, slow motion | Wheels | Dynamic locomotion |

---

## Recommendations for QuadX

### Phased Development Approach

```
┌─────────────────────────────────────────────────────────────────┐
│                 RECOMMENDED DEVELOPMENT PATH                     │
└─────────────────────────────────────────────────────────────────┘

Phase 1: Position Control (Weeks 1-3)
├── Use current Gazebo plugin setup
├── Define static poses (stand, sit, crouch, stretch)
├── Implement pose transitions with trajectory interpolation
├── Learn kinematics and joint limits
└── Deliverable: Robot can stand up, sit down, hold poses

     │
     ▼

Phase 2: Walking Gaits (Weeks 4-6)
├── Still using position control
├── Implement foot trajectory planning
├── Add simple gaits:
│   ├── Crawl (one leg at a time)
│   ├── Walk (two legs, alternating)
│   └── Trot (diagonal pairs)
├── Use inverse kinematics for foot placement
└── Deliverable: Robot can walk slowly on flat ground

     │
     ▼

Phase 3: ros2_control Migration (Weeks 7-8)
├── Set up ros2_control infrastructure
├── Use gz_ros2_control (newer, better than gazebo_ros2_control)
├── Migrate existing controllers
└── Deliverable: Same functionality but portable to hardware

     │
     ▼

Phase 4: Effort Control (Weeks 9+)
├── Implement effort-based controllers
├── Add impedance control for compliance
├── Dynamic gaits: trot, bound, gallop
├── Jumping and landing
└── Deliverable: Dynamic, responsive locomotion
```

### Why This Order?

1. **Position control first**
   - Understand the robot's kinematics
   - Debug mechanical issues
   - Build intuition for joint limits and coordination
   - Low risk of damage

2. **Walking before effort control**
   - Proves your gait planning works
   - Position control gaits can be fast enough for demos
   - Identifies which behaviors truly need effort control

3. **ros2_control before effort control**
   - Clean architecture for complex controllers
   - Hardware interfaces ready for real motors
   - Better tooling and visualization

4. **Effort control last**
   - Requires solid understanding of dynamics
   - Easy to destabilize the robot
   - Most powerful but most complex

---

## Practical Implementation Guide

### Pose Definition System

Create a systematic way to define and use poses:

```python
# poses.py - Define all robot poses
from dataclasses import dataclass
from typing import List

@dataclass
class QuadXPose:
    """A complete pose for QuadX (12 joint angles)"""
    name: str
    # Format: [FR_hip, FR_thigh, FR_calf, FL_*, RR_*, RL_*]
    joint_positions: List[float]
    
    @property
    def joint_names(self) -> List[str]:
        return [
            'FR_hip_joint', 'FR_thigh_joint', 'FR_calf_joint',
            'FL_hip_joint', 'FL_thigh_joint', 'FL_calf_joint',
            'RR_hip_joint', 'RR_thigh_joint', 'RR_calf_joint',
            'RL_hip_joint', 'RL_thigh_joint', 'RL_calf_joint'
        ]

# Standard poses
STAND = QuadXPose(
    name="stand",
    joint_positions=[
        0.0,  0.8, -1.6,   # FR: neutral hip, moderate forward, bent knee
        0.0,  0.8, -1.6,   # FL
        0.0,  0.8, -1.6,   # RR  
        0.0,  0.8, -1.6    # RL
    ]
)

SIT = QuadXPose(
    name="sit",
    joint_positions=[
        0.0,  0.4, -0.9,   # FR: less forward, less bent
        0.0,  0.4, -0.9,   # FL
        0.0,  1.5, -2.5,   # RR: rear legs tucked
        0.0,  1.5, -2.5    # RL
    ]
)

CROUCH = QuadXPose(
    name="crouch",
    joint_positions=[
        0.0,  1.2, -2.4,   # FR: very forward, very bent
        0.0,  1.2, -2.4,   # FL
        0.0,  1.2, -2.4,   # RR  
        0.0,  1.2, -2.4    # RL
    ]
)
```

### Trajectory Interpolation

Smooth transitions between poses:

```python
import numpy as np
from typing import List

def interpolate_poses(start: List[float], 
                     end: List[float], 
                     duration: float, 
                     frequency: float = 50.0) -> List[List[float]]:
    """
    Generate smooth trajectory between two poses.
    
    Uses cosine interpolation for smooth acceleration/deceleration.
    """
    n_points = int(duration * frequency)
    trajectory = []
    
    for i in range(n_points + 1):
        # Cosine interpolation (smooth start/end)
        t = i / n_points
        alpha = (1 - np.cos(t * np.pi)) / 2
        
        # Interpolate each joint
        pose = [
            start[j] + alpha * (end[j] - start[j])
            for j in range(len(start))
        ]
        trajectory.append(pose)
    
    return trajectory
```

### Simple Walking Gait

Basic crawl gait (move one leg at a time):

```python
class CrawlGait:
    """
    Crawl gait: Move one leg at a time
    
    Sequence: FR → FL → RR → RL → repeat
    """
    
    def __init__(self, step_length=0.05, step_height=0.03, step_duration=0.5):
        self.step_length = step_length
        self.step_height = step_height
        self.step_duration = step_duration
        
        # Leg order for crawl
        self.leg_sequence = ['FR', 'FL', 'RR', 'RL']
        
    def generate_foot_trajectory(self, leg: str, t: float):
        """
        Generate a semicircular foot trajectory for one step.
        
        t: 0.0 = start of step, 1.0 = end of step
        """
        # Horizontal motion (forward)
        x = self.step_length * (2 * t - 1)  # -step_len to +step_len
        
        # Vertical motion (lift)
        z = self.step_height * np.sin(np.pi * t)  # 0 → peak → 0
        
        return x, z
```

---

## Common Pitfalls

### Pitfall 1: Ignoring Joint Limits

**Problem:** Commanding positions outside joint limits causes oscillation or damage.

**Solution:** Always clamp commands to safe ranges:

```python
def clamp_to_limits(positions: List[float]) -> List[float]:
    """Ensure positions are within URDF joint limits"""
    limits = {
        'hip': (-1.0472, 1.0472),
        'thigh': (-1.5708, 3.4907),
        'calf': (-2.7227, -0.83776)
    }
    
    clamped = []
    for i, pos in enumerate(positions):
        joint_type = ['hip', 'thigh', 'calf'][i % 3]
        lo, hi = limits[joint_type]
        clamped.append(max(lo, min(hi, pos)))
    return clamped
```

### Pitfall 2: Jerky Motion

**Problem:** Sending discrete pose commands creates jerky motion.

**Solution:** Always interpolate between poses:

```python
# BAD: Jump to new pose
send_pose(STAND)
time.sleep(1)
send_pose(SIT)  # Instant jump!

# GOOD: Smooth transition
trajectory = interpolate_poses(STAND.joint_positions, SIT.joint_positions, duration=2.0)
for pose in trajectory:
    send_pose(pose)
    time.sleep(1/50)  # 50 Hz
```

### Pitfall 3: Forgetting Gravity

**Problem:** Robot collapses when you enable physics because initial pose isn't load-bearing.

**Solution:** Start with a stable "pre-stand" pose:

```python
# Start in a low, stable crouch before standing
sequence = [CROUCH, STAND]  # Gradual rise
for pose in sequence:
    transition_to(pose, duration=2.0)
```

### Pitfall 4: Not Using IMU Feedback

**Problem:** Robot tips over because you're not monitoring balance.

**Solution:** Subscribe to IMU and adjust poses:

```python
def balance_correction(imu_msg):
    """Adjust stance based on body orientation"""
    roll = imu_msg.orientation.x  # Simplified
    pitch = imu_msg.orientation.y
    
    # If tilting right, shift weight left
    if roll > 0.05:  # 0.05 rad threshold
        adjust_leg_heights(left_higher=True)
```

---

## References

### Essential Reading

1. **ros2_control Documentation**
   - https://control.ros.org/
   - Start with "Getting Started" and "Hardware Components"

2. **Gazebo ROS Plugins**
   - https://gazebosim.org/docs/fortress/ros2_integration
   - Reference for available plugins

3. **Quadruped Control Theory**
   - MIT Cheetah papers for advanced concepts
   - "Introduction to Humanoid Robotics" by Kajita (applicable to quadrupeds)

### Video Resources

- Boston Dynamics technical talks on YouTube
- ETH Zurich legged robotics lectures
- ros2_control tutorials on Articulated Robotics channel

---

## Summary

| Goal | Approach | Timeline |
|------|----------|----------|
| Learn the robot | Position control + current plugins | Week 1-2 |
| Basic behaviors (stand/sit) | Pose definitions + interpolation | Week 2-3 |
| Simple walking | Gait planning + position control | Week 4-6 |
| Production code | Migrate to ros2_control | Week 7-8 |
| Dynamic gaits | Effort control | Week 9+ |

Start simple, build incrementally, and don't skip steps. Position control will get you surprisingly far, and understanding it deeply will make effort control easier when you need it.

---

*Document created for the QuadX project. Last updated: January 2026.*
