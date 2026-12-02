# quadx_description Package Documentation

> **Complete reference for the QuadX robot URDF description package.**

## Package Overview

| Property | Value |
|----------|-------|
| **Package Name** | `quadx_description` |
| **Version** | 1.0.0 |
| **Build Type** | ament_cmake |
| **Robot Model** | Go2-based quadruped (QuadX) |

The `quadx_description` package contains the URDF/XACRO model for the QuadX quadruped robot, including visual meshes, collision geometries, inertial properties, and Gazebo simulation plugins.

---

## Package Structure

```
quadx_description/
├── CMakeLists.txt          # Build configuration
├── package.xml             # Package manifest
├── config/                 # Configuration files
│   ├── joint_names_go2_description.yaml
│   ├── robot_control.yaml  # ROS 1 style (legacy reference)
│   └── ros2_controllers.yaml   # ros2_control config (disabled)
├── dae/                    # Collada mesh files (with materials)
│   ├── base.dae
│   ├── calf.dae, calf_mirror.dae
│   ├── foot.dae
│   ├── hip.dae
│   └── thigh.dae, thigh_mirror.dae
├── meshes/                 # STL mesh files (geometry only)
│   ├── base.stl
│   ├── calf.stl, calf_mirror.stl
│   ├── foot.stl
│   ├── hip.stl
│   └── thigh.stl, thigh_mirror.stl
├── launch/                 # Launch files
│   ├── display.launch.py   # RViz visualization
│   └── gazebo.launch.py    # Gazebo simulation
├── rviz/                   # RViz configurations
│   └── check_joint.rviz
├── urdf/                   # Generated URDF
│   └── go2_description.urdf
└── xacro/                  # Source XACRO files
    ├── robot.xacro         # Main robot definition
    ├── const.xacro         # Physical constants
    ├── materials.xacro     # Color definitions
    ├── leg.xacro           # Leg macro
    ├── gazebo.xacro        # Gazebo plugins
    ├── ros2_control.xacro  # ros2_control (disabled)
    └── transmission.xacro  # Transmission definitions
```

---

## XACRO Architecture

The robot model is built from modular XACRO files:

```
robot.xacro (Main Entry Point)
    │
    ├── const.xacro        ─── Physical dimensions, masses, inertias
    ├── materials.xacro    ─── Color definitions (orange, black, green, etc.)
    ├── leg.xacro          ─── Parametric leg macro (used 4 times)
    └── gazebo.xacro       ─── Simulation plugins and physics properties
```

### robot.xacro
**Location:** `xacro/robot.xacro`

The main entry point that assembles the complete robot.

**Features:**
- DEBUG mode for fixing robot in space
- Base link and trunk with body mesh
- IMU link with attached sensor
- Four leg instances (FR, FL, RR, RL)

**Arguments:**
| Argument | Default | Description |
|----------|---------|-------------|
| `DEBUG` | `false` | When true, fixes robot to world frame |

**Key Links:**
| Link Name | Description |
|-----------|-------------|
| `base` | Root link (virtual, 1mm box) |
| `trunk` | Main body with mesh visualization |
| `imu_link` | IMU sensor attachment point |
| `front_camera` | Camera mount point |

---

### const.xacro
**Location:** `xacro/const.xacro`

Physical constants and robot dimensions.

**Kinematic Parameters:**
| Parameter | Value | Description |
|-----------|-------|-------------|
| `thigh_offset` | 0.0955 m | Hip to thigh distance |
| `thigh_length` | 0.213 m | Thigh link length |
| `calf_length` | 0.213 m | Calf link length |

**Joint Limits:**
| Joint | Min | Max | Max Velocity | Max Torque |
|-------|-----|-----|--------------|------------|
| Hip | -60° | +60° | 30.1 rad/s | 23.7 Nm |
| Thigh | -90° | +200° | 30.1 rad/s | 23.7 Nm |
| Calf | -156° | -48° | 20.06 rad/s | 35.55 Nm |

**Mass Properties:**
| Component | Mass (kg) |
|-----------|-----------|
| Trunk | 6.921 |
| Hip | 0.678 |
| Thigh | 1.152 |
| Calf | 0.154 |
| Foot | 0.06 |
| **Total Robot** | ~12.3 kg |

---

### materials.xacro
**Location:** `xacro/materials.xacro`

Color definitions for visualization.

**Available Materials:**
| Material Name | RGBA | Use Case |
|---------------|------|----------|
| `orange` | (1.0, 0.42, 0.04, 1.0) | Robot body and legs |
| `green` | (0.0, 0.8, 0.0, 1.0) | Rotor visualization |
| `black` | (0.0, 0.0, 0.0, 1.0) | General |
| `grey` | (0.2, 0.2, 0.2, 1.0) | General |
| `red` | (0.8, 0.0, 0.0, 1.0) | IMU link |

---

### leg.xacro
**Location:** `xacro/leg.xacro`

Parametric macro for generating robot legs.

**Macro Parameters:**
| Parameter | Type | Description |
|-----------|------|-------------|
| `name` | string | Leg prefix (FR, FL, RR, RL) |
| `mirror` | int | ±1 for left/right mirroring |
| `mirror_dae` | bool | Mesh mirroring flag |
| `front_hind` | int | ±1 for front/rear |
| `front_hind_dae` | bool | Mesh front/rear flag |

**Generated Links per Leg:**
| Link | Joint Type | Parent |
|------|------------|--------|
| `{name}_hip` | revolute | trunk |
| `{name}_hip_rotor` | fixed | trunk |
| `{name}_thigh` | revolute | hip |
| `{name}_thigh_rotor` | fixed | hip |
| `{name}_calf` | revolute | thigh |
| `{name}_calf_rotor` | fixed | thigh |
| `{name}_foot` | fixed | calf |

---

### gazebo.xacro
**Location:** `xacro/gazebo.xacro`

Gazebo simulation configuration and plugins.

**Plugins:**

| Plugin | Library | Purpose | Topic |
|--------|---------|---------|-------|
| Joint State Publisher | `libgazebo_ros_joint_state_publisher.so` | Publishes joint states | `/joint_states` |
| Joint Trajectory | `libgazebo_ros_joint_pose_trajectory.so` | Accepts trajectory commands | `/set_joint_trajectory` |
| IMU Sensor | `libgazebo_ros_imu_sensor.so` | IMU data | `/quadx/imu/data` |

**Physics Properties:**

| Link | μ1 | μ2 | kp | kd |
|------|-----|-----|-----|-----|
| Trunk | 0.2 | 0.2 | 1e6 | 1.0 |
| Foot | 0.6 | 0.6 | 1e6 | 1.0 |
| Other | 0.2 | 0.2 | - | - |

---

## Launch Files

### display.launch.py
**Purpose:** Visualize robot in RViz with joint slider GUI.

**Usage:**
```bash
ros2 launch quadx_description display.launch.py
```

**Arguments:**
| Argument | Default | Description |
|----------|---------|-------------|
| `use_sim_time` | `false` | Use simulation clock |
| `rviz_config_file` | `check_joint.rviz` | RViz config path |

**Nodes Launched:**
| Node | Package | Purpose |
|------|---------|---------|
| `robot_state_publisher` | robot_state_publisher | TF publisher |
| `joint_state_publisher_gui` | joint_state_publisher_gui | Joint sliders |
| `rviz2` | rviz2 | Visualization |

---

### gazebo.launch.py
**Purpose:** Spawn robot in Gazebo simulation.

**Usage:**
```bash
ros2 launch quadx_description gazebo.launch.py
ros2 launch quadx_description gazebo.launch.py gui:=false  # Headless
```

**Arguments:**
| Argument | Default | Description |
|----------|---------|-------------|
| `use_sim_time` | `true` | Use simulation clock |
| `world` | `''` | World file to load |
| `gui` | `true` | Show Gazebo GUI |

**Nodes Launched:**
| Node | Package | Purpose |
|------|---------|---------|
| `robot_state_publisher` | robot_state_publisher | TF publisher |
| `spawn_entity` | gazebo_ros | Spawn URDF in Gazebo |

**Spawn Position:** (0, 0, 0.5) - 0.5m above ground

---

## Topics & Services

### Published Topics (from Gazebo plugins)

| Topic | Type | Rate | Description |
|-------|------|------|-------------|
| `/joint_states` | sensor_msgs/JointState | 100 Hz | All joint positions/velocities |
| `/quadx/imu/data` | sensor_msgs/Imu | 1000 Hz | IMU orientation, angular velocity, acceleration |
| `/tf` | tf2_msgs/TFMessage | varies | Robot transforms |

### Subscribed Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/set_joint_trajectory` | trajectory_msgs/JointTrajectory | Command joint positions |

---

## Robot Kinematics

### Coordinate Frame
- **X:** Forward (red in RViz)
- **Y:** Left (green in RViz)  
- **Z:** Up (blue in RViz)

### Joint Names
```
FR_hip_joint, FR_thigh_joint, FR_calf_joint
FL_hip_joint, FL_thigh_joint, FL_calf_joint
RR_hip_joint, RR_thigh_joint, RR_calf_joint
RL_hip_joint, RL_thigh_joint, RL_calf_joint
```

### Kinematic Chain (per leg)
```
trunk → hip (revolute, X-axis)
   └→ thigh (revolute, Y-axis)
       └→ calf (revolute, Y-axis)
           └→ foot (fixed)
```

---

## Regenerating URDF

If you modify any XACRO file, regenerate the URDF:

```bash
cd /home/sai/ros_ws/quadx
source install/setup.bash
xacro quadx_description/xacro/robot.xacro > quadx_description/urdf/go2_description.urdf
```

Then rebuild and re-source:
```bash
colcon build --packages-select quadx_description
source install/setup.bash
```

---

## Dependencies

| Dependency | Purpose |
|------------|---------|
| robot_state_publisher | TF broadcasting |
| joint_state_publisher_gui | Interactive joint control |
| xacro | XACRO to URDF conversion |
| rviz2 | Visualization |
| gazebo_ros | Gazebo-ROS integration |
| gazebo_ros2_control | ros2_control (disabled) |
| ros2_controllers | Controller plugins (disabled) |

---

## Troubleshooting

### Robot appears red in RViz
**Cause:** Material tags not applied to STL meshes.  
**Solution:** Ensure `<material name="orange"/>` is uncommented in XACRO files.

### Joint limits not respected
**Cause:** Gazebo plugin doesn't enforce URDF limits by default.  
**Solution:** Use the `/set_joint_trajectory` topic with clamped values.

### Robot falls through ground
**Cause:** Collision elements or spawn height issue.  
**Solution:** Check spawn z-height (0.5m) and collision geometries.

---

*Documentation generated for quadx_description v1.0.0*
