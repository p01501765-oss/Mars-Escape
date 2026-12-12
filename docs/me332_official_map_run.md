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

平地通过路线沿中央区域东侧绕行。官方起点、跨越台阶、官方终点的连续任务以及官方地图上的识别和抓取尚未验证。

- 平地首轮 [日志](evidence/me332_nav.log) · [位姿](evidence/me332_nav.csv)
- 平地通过 [日志](evidence/me332_nav_waypoints.log) · [位姿](evidence/me332_nav_waypoints.csv)
- 台阶 [首轮日志](evidence/me332_stairs.log) · [几何触地复测日志](evidence/me332_stairs_geometry.log) · [控制器日志](evidence/me332_stairs_geometry_launch.log)
- [第一阶日志](evidence/me332_stairs_posefix.log) · [第一阶截图](evidence/me332_stair1_posefix.png)
- [登顶画面](evidence/me332_stairs_reach_up.png) · [台阶实测轨迹](evidence/me332_stair_trace.png) · [登顶及下阶失败日志](evidence/me332_stairs_reach.log) · [台阶原始位姿](evidence/me332_stairs_reach.csv)

## 复现

在 WSL 的 `~/Mars-Escape` 内加载 Humble 和本地 Gazebo 控制工作区，再加载项目 `install/setup.bash`。测试使用 Gazebo Harmonic。以下每次启动都要把控制终端的 `ROS_DOMAIN_ID` 和 `GZ_PARTITION` 设为对应的值，后者见启动日志中的 `Gazebo Transport partition`。分别启动两次仿真。

首次同步源码后，在 WSL 执行 `chmod +x src/mars_robot_description/scripts/run_me332_navigation.py src/mars_robot_description/scripts/run_stair_demo.py`，再用 `colcon build --symlink-install --packages-select quadx_gazebo quadx_controller mars_robot_description` 构建。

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
