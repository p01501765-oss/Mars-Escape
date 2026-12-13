# ME332 官方地图实验记录 · 2026-12-12

## 输入与布置

- 使用老师提供的 `me332_final_project_ign.world` 作为 Gazebo Harmonic 的输入，保留原墙体、红色障碍、起终点标记和三个原始目标。Classic 文件保留作另一仿真版本的参考。
- 从 SDF 核对起点 `(0, 0)`、终点 `(-6, -6)`。参考视频在约 2.5 s 接近台阶、约 10 s 经过平台、约 17.5 s 离开台阶。视频用来参考动作顺序。
- 中央台阶从东向西通过，中心线 `y=-3.76`，台阶覆盖 `x=-1.35` 到 `-3.45`。三级落差均为 10 cm，普通踏面深 32 cm，顶部平台深 82 cm，宽 85 cm。入口平地加红、绿、蓝三球。生成脚本会检查台阶与原墙体的碰撞盒不相交。
- 平地 Nav2 地图将台阶标为占用区，台阶控制器另行处理其高度和落脚。

[Gazebo 场景俯视](evidence/me332_official_scene.png) · [台阶近景](evidence/me332_stairs_runtime.png) · [实测平地轨迹](evidence/me332_route_trace.png)

## 按实际顺序记录

| 次序 | 做了什么 | Gazebo 验证结果 |
| --- | --- | --- |
| 1 | 生成官方场景与占用图，编译三个项目包 | 场景及机器人成功加载 |
| 2 | 用最终完整路线直接规划 | Nav2 生成 941 点路径，机器人在右侧弯道附近停止，实测约 `(-0.777, -4.021)` |
| 3 | 用 Gazebo 位姿提供仿真定位，并加入四个转弯点，再导航到终点 | **通过**。Gazebo 实测到达 `(-5.873, -6.005)`，离标记约 0.127 m。脚本记录约 106 s |
| 4 | 在官方地图内单独从台阶入口朝西启动准静态步态 | 首轮右后脚接触话题未确认。换算 Gazebo 小腿位姿，脚心约在地面上 20 mm，与脚球半径一致 |
| 5 | 增加官方场景的几何触地检查 | 越过入口，前进至第一阶附近。随后右前脚未确认触地，未完成三上三下 |
| 6 | 按实测机身高度和姿态修正摆动脚 | 日志记录 `UP 1`，机身沿台阶前进 0.149 m，高度 0.369 m。下一次右前脚落脚未确认 |
| 7 | 按腿长限制紧凑台阶的前伸距离 | **三级上台阶与登顶均通过**。平台处机身高度 0.571 m。准备下第一级时横滚达到 −1.112 rad，停止测试 |

本轮的平地通过路线沿中央区域东侧绕行。后续已经单独验证入口三色识别和入口蓝球抓取，完整携球越障仍待验证。[后续记录](me332_v2_comparison.md) · [终点放球联调](me332_stair_and_goal_placement.md)

- 平地首轮 [日志](evidence/me332_nav.log) · [位姿](evidence/me332_nav.csv)
- 平地通过 [日志](evidence/me332_nav_waypoints.log) · [位姿](evidence/me332_nav_waypoints.csv)
- 台阶 [首轮日志](evidence/me332_stairs.log) · [几何触地复测日志](evidence/me332_stairs_geometry.log) · [控制器日志](evidence/me332_stairs_geometry_launch.log)
- [第一阶日志](evidence/me332_stairs_posefix.log) · [第一阶截图](evidence/me332_stair1_posefix.png)
- [登顶画面](evidence/me332_stairs_reach_up.png) · [台阶实测轨迹](evidence/me332_stair_trace.png) · [登顶及下阶失败日志](evidence/me332_stairs_reach.log) · [台阶原始位姿](evidence/me332_stairs_reach.csv)

## 复现

在 WSL 的 `~/Mars-Escape` 内加载 Humble 和本地 Gazebo 控制工作区，再加载项目 `install/setup.bash`。测试使用 Gazebo Harmonic。以下每次启动都要把控制终端的 `ROS_DOMAIN_ID` 和 `GZ_PARTITION` 设为对应的值，后者见启动日志中的 `Gazebo Transport partition`。分别启动两次仿真。

在 WSL 的 Linux 文件系统克隆项目后，用 `colcon build --symlink-install --packages-select quadx_gazebo quadx_controller mars_robot_description` 构建。

### 官方起点到终点

```bash
export GZ_VERSION=harmonic ROS_DOMAIN_ID=141
sim_share=$(ros2 pkg prefix --share quadx_gazebo)
ros2 launch mars_robot_description mars_gazebo.launch.py \
  gui:=true rviz:=false spawn_yaw:=-1.5707963 \
  navigation:=true use_amcl:=false ground_truth_localization:=true goal_tolerance:=0.13 \
  world:="$sim_share/world/me332_course.sdf" map:="$sim_share/maps/me332_course.yaml"
```

```bash
ros2 run mars_robot_description run_me332_navigation.py --csv /tmp/me332_nav.csv
```

### 中央台阶独立测试

```bash
export GZ_VERSION=harmonic ROS_DOMAIN_ID=143
sim_share=$(ros2 pkg prefix --share quadx_gazebo)
ros2 launch mars_robot_description mars_gazebo.launch.py \
  gui:=true spawn_x:=-.85 spawn_y:=-3.76 spawn_yaw:=3.14159265 \
  stair_static_gait:=true stair_me332:=true world:="$sim_share/world/me332_course.sdf"
```

```bash
ros2 run mars_robot_description run_stair_demo.py \
  --confirm-course --me332 --timeout 420 --csv /tmp/me332_stairs.csv
```

### 2026-12-13 出口平地到终点

原路线要求机器人在出口附近朝南停稳，复测 80 秒仍停在首个路点附近。将首个路点移至通道内的 `(-3.22, -4.68)`，朝向正东，便于接续下一段直行。修改仅在 `--from-stair-exit` 下生效。

两次独立测试从出口平地空载起步，使用 Gazebo 位姿辅助定位。默认伸臂和预设收臂各运行一次。预设收臂试验在隔离环境中将肩、肘、腕的初始位置设为 −1.0、−1.95、1.25 rad，并通过关节反馈确认。出口处现场收臂曾因肩关节未到位停止。下阶后的控制交接和携球行走仍待联测。

| 起始姿态 | 导航用时 | 距终点中心 | 轨迹 |
| --- | ---: | ---: | --- |
| 默认伸臂 | 234.2 秒 | 11.0 cm | [CSV](evidence/me332_exit_nav_unfolded_2026-12-13.csv) |
| 预设收臂 | 137.3 秒 | 12.2 cm | [CSV](evidence/me332_exit_nav_folded_2026-12-13.csv) |

[导航日志](evidence/me332_exit_nav_2026-12-13.log)

![两次出口导航的实测轨迹](evidence/me332_exit_nav_2026-12-13.png)

独立复现默认伸臂试验时，在已加载工作区环境的终端启动仿真。

```bash
export ROS_DOMAIN_ID=133 ROS_LOCALHOST_ONLY=1
sim_share=$(ros2 pkg prefix --share quadx_gazebo)
ros2 launch mars_robot_description mars_gazebo.launch.py \
  gui:=false spawn_x:=-3.82 spawn_y:=-3.76 spawn_yaw:=3.14159265 \
  navigation:=true use_amcl:=false ground_truth_localization:=true \
  goal_tolerance:=0.13 stair_me332:=true \
  world:="$sim_share/world/me332_course.sdf" map:="$sim_share/maps/me332_course.yaml"
```

等启动日志出现 `Managed nodes are active`，在第二个终端加载相同环境并填入启动日志显示的分区值。

```bash
export ROS_DOMAIN_ID=133 ROS_LOCALHOST_ONLY=1
export GZ_PARTITION='替换为 Gazebo Transport partition 的值'
ros2 run mars_robot_description run_me332_navigation.py \
  --from-stair-exit --csv /tmp/me332_exit.csv
```

接续已有仿真时，沿用该会话的 ROS 域、网络设置和 Gazebo 分区。确认已切回平地控制后，直接执行最后一条导航命令。四个路点均通过并出现 `NAV PASS` 即完成该段。
