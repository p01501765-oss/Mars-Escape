# Gazebo 连续导航与抓取演示

已在 Ubuntu 22.04 / ROS 2 Humble / Gazebo Harmonic 中运行通过。自制 4×4 迷宫中的流程为：Nav2 经过七个路径点 → 下视 RGB 相机识别橙色圆柱 → 检查圆柱未被撞走 → 抓取、抬升并放回。此演示仍使用 Gazebo 位姿辅助定位、预设的抓取目标坐标和颜色识别，不代表已适配 TA 的统一场景或完成未知目标位置估计。

先在 WSL 中重新构建项目：`cd ~/Mars-Escape && GZ_VERSION=harmonic colcon build --symlink-install`。请停止旧的仿真会话后再运行。

终端 1：

```bash
source /opt/ros/humble/setup.bash
source ~/gz_ros2_control_ws/install/setup.bash
source ~/Mars-Escape/install/setup.bash
export ROS_DOMAIN_ID=86
ros2 launch mars_robot_description mars_gazebo.launch.py \
  gui:=true spawn_x:=-3.6 spawn_yaw:=1.57079632679 \
  navigation:=true use_amcl:=false \
  ground_truth_localization:=true goal_tolerance:=0.04 \
  world:=$HOME/Mars-Escape/install/quadx_gazebo/share/quadx_gazebo/world/mission_maze.sdf \
  map:=$HOME/Mars-Escape/install/quadx_gazebo/share/quadx_gazebo/maps/mission_maze.yaml
```

等待日志显示 `Managed nodes are active`，记下 `Gazebo Transport partition`，然后在终端 2 使用相同的 `ROS_DOMAIN_ID`：

```bash
source /opt/ros/humble/setup.bash
source ~/gz_ros2_control_ws/install/setup.bash
source ~/Mars-Escape/install/setup.bash
export ROS_DOMAIN_ID=86
export GZ_PARTITION=<终端 1 打印的值>
ros2 run mars_robot_description run_mission_demo.py --confirm-clear --maze --timeout 700
```

每次运行使用新的仿真会话。成功标准是终端 2 依次出现 7 个 `MAZE WAYPOINT`、`TARGET STATIONARY`、`TARGET DETECTED`、抬升与放置 `PASS`、最终 `MISSION PASS`。本次成功记录见 [maze_detect_grasp_2026-12-10.log](evidence/maze_detect_grasp_2026-12-10.log)。

## 圆柱体被碰走的修复

旧路线从北向南进入终点房间，机器人经过圆柱所在的 y≈0.254 m 位置，曾将它撞到约 (-0.234, 1.622) m。新路线先到 (-1.2, 0)，再从西侧沿 y≈0 进入终点；圆柱留在侧面，复现运行中导航结束时位移为 0.000 m。抓取前额外检查目标位移，超过 0.012 m 即终止任务。

机械臂插值步长由 0.018 增至 0.025 rad，步骤前等待由 0.06 降至 0.05 秒；本次机械臂阶段约 173 秒，先前空场运行约 208 秒。速度会受机器负载影响，必须以最终抓放检查为准。
