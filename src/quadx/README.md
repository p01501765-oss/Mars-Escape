# QuadX

![quadx](docs/images/quadx_rviz_gazebo.png)

![Autonomous Navigation Demo](docs/video/autonomous_navigation.gif)

ROS 2–based quadruped simulation for terrain-adaptive locomotion and autonomous navigation.

- Stable standing and open-loop walking gaits on flat terrain
- IMU, joint encoders, and contact sensors for state estimation
- Body orientation and velocity estimation with contact constraints
- Slip detection and unstable foothold flagging
- Terrain property estimation (slope, surface roughness)
- Adaptive gait parameters (step height, stance duration, body posture, load distribution)
- Failure detection and recovery behaviors
- SLAM-based mapping and Nav2 autonomous navigation
- Simulation-to-real transfer path with validation against fixed-gait baselines

Simulation uses the Unitree Go2 robot description with a custom gait controller on ROS 2 control.

> **Status:** Phases 1–3 complete. Phase 4 is ongoing. See [Development Roadmap](docs/development_roadmap.md) for details.

## Tech Stack

| Layer | Technology |
|-------|------------|
| Framework | ROS 2 Humble |
| Simulation | Gazebo Fortress (Ignition) |
| Control | gz_ros2_control |
| Navigation | Nav2 |
| Perception | Depth cameras, IMU, LiDAR |
| Locomotion | Custom model-based controller |

## Quick Start

### Prerequisites

```bash
# Install Gazebo Fortress and ROS–Gazebo bridges
sudo apt install ros-humble-ros-gz \
                 ros-humble-gz-ros2-control \
                 ros-humble-ros-gz-sim \
                 ros-humble-ros-gz-bridge
```

### Build

```bash
cd ~/ros_ws/quadx
colcon build
source install/setup.bash
```

### Launch Simulation

**Empty World (default):**
```bash
ros2 launch quadx_bringup gazebo_sim_world.launch.py
```

**Testbed Playground World:**
```bash
ros2 launch quadx_bringup testbed_world.launch.py
```

**Launch Options:**
```bash
# Without RViz
ros2 launch quadx_bringup gazebo_sim_world.launch.py rviz:=false

# Without joystick (uses keyboard teleop)
ros2 launch quadx_bringup gazebo_sim_world.launch.py joy:=false
```

### Control Robot

Joystick control is enabled by default. Use the left analog stick for velocity control.

Alternative keyboard control:
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

## Mapping and Navigation

All mapping and navigation experiments use the testbed playground world.

### Launch Testbed World

```bash
ros2 launch quadx_bringup testbed_world.launch.py
```

### Part 1: Mapping (SLAM)

Build a map using SLAM Toolbox:
```bash
ros2 launch quadx_mapping slam_mapping.launch.py
```
Drive the robot around the environment to generate a map.

### Part 2: Autonomous Navigation

Navigate using the saved map:
```bash
ros2 launch quadx_navigation navigation.launch.py
```
Set the initial pose and navigation goals in RViz to start autonomous navigation.

## Key Features

- **Stair Climbing** — Inverse kinematics–based foot placement and trajectory planning for step negotiation
- **Rough Terrain Locomotion** — Custom gait controller with ground reaction force (GRF) estimation
- **Autonomous Navigation** — Nav2 integration with custom costmap configuration suitable for legged robots
- **Multiple Gaits** — REST, TROT, CRAWL, and STAND modes with automatic transitions
- **Perception Integration** — IMU, depth camera, and LiDAR used for navigation and stability monitoring

## Technical Challenges Addressed

- Whole-body inverse kinematics for dynamic foot trajectory generation
- Contact dynamics and ground reaction force estimation
- Gait transition logic between flat ground and stair climbing
- Integration of legged locomotion with classical SLAM and navigation pipelines

## Package Structure

| Package | Description |
|---------|-------------|
| `quadx_bringup` | Unified launch files for complete simulation setup |
| `quadx_description` | URDF/Xacro robot model and ros2_control configuration |
| `quadx_gazebo` | Gazebo Fortress simulation worlds and launch files |
| `quadx_controller` | Custom legged locomotion controller and gait generators |
| `quadx_msgs` | Custom ROS 2 messages and services |

## Future Extensions

- LLM-based high-level task interface for natural language commands
- Agentic task planning layer for mode selection and mission sequencing
- Terrain-adaptive gait parameter tuning based on online estimation

## Documentation

- [Development Roadmap](docs/development_roadmap.md) – Phased research and implementation plan
- [Control Strategy](docs/control_strategy_guide.md) – Locomotion controller architecture
- [Robot Description](docs/quadx_description.md) – URDF and kinematic configuration

## Acknowledgments

- Robot description based on [Unitree Go2](https://github.com/unitreerobotics)
- Locomotion controller architecture and Gazebo setup inspired by [go2_ros2_sim_py](https://github.com/abutalipovvv/go2_ros2_sim_py) by abutalipovvv
- Gait controllers adapted from [spotMicro](https://github.com/mike4192/spotMicro) by mike4192 and [notspot](https://github.com/lnotspotl/notspot_sim_py) by lnotspotl
- SLAM powered by [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox)
- Navigation stack powered by [Nav2](https://github.com/ros-planning/navigation2)
