# 台阶越障验证（2026-12-11）

## 准静态步态复测

在原有越障场景上加入专用的准静态步态。每次抬脚前，机身先向另外三只脚围成的支撑三角形移动。足端分段抬升、越过边缘、下降，Gazebo 接触传感器确认落脚后才切换到下一条腿。控制器使用仿真实测机身位置修正台阶边缘与计划落点的相对位置。

试验 17 上完三级台阶，机身由约 0.27 m 升到 0.57 m。开始下降时，右前脚未确认触地，机器人在 x=2.165 m 保持直立并停止。[登顶截图](evidence/stair_static17_crest.png) · [轨迹](evidence/stair_static17_trace.png) · [日志](evidence/stair_trial17.log)

试验 21 再次上完三级，平台峰值 0.572 m。右前脚下阶时仍未确认触地，机器狗在 x=2.159 m 停止。原日志首行标记 TROT，但该轮启动的是 `stair_static_gait:=true`，首行来自演示脚本的通用速度命令路径。[轨迹](evidence/stair_static21_trace.png) · [日志](evidence/stair_trial21.log) · [原始位姿](evidence/stair_trial21.csv)

单独从平台启动的下降试验用于定位问题。早期试验测得右前膝的命令为 0 rad，实际位置达到模型的 −0.83776 rad 限位。后续把机身先移近承重前脚并降低，再用测得的机身高度与 IMU 姿态修正摆动脚。单独的下降段测试和完整入口到出口测试分别记录。

试验 31 从平台 x≈1.90 m 开始，采用前脚先下、后脚跟进的顺序。左后脚未确认触地，机身停在 x≈2.064 m。完整的三上三下目前未通过。[下降位姿采样](evidence/stair_descent31_pose.log) · [控制器日志](evidence/stair_descent31_controller.log)

该步态使用 Gazebo 真值和已知台阶几何，适用于本课程场景。在已加载 Humble、`gz_ros2_control` 与项目工作空间的终端中启动：

```bash
export GZ_VERSION=harmonic ROS_DOMAIN_ID=120
ros2 launch mars_robot_description mars_gazebo.launch.py \
  gui:=true spawn_x:=-1.2 stair_static_gait:=true \
  world:=$HOME/Mars-Escape/install/quadx_gazebo/share/quadx_gazebo/world/stair_course.sdf
```

在另一终端加载同一工作空间，设置相同的 `ROS_DOMAIN_ID`，并将 `GZ_PARTITION` 设为启动输出中 `Gazebo Transport partition` 的值，运行：

```bash
ros2 run mars_robot_description run_stair_demo.py \
  --confirm-course --timeout 900 --csv /tmp/stair_static.csv
```

## 课件要求与场景

课件的越障加分项要求：自行设计仿真环境，至少三级上台阶和三级下台阶；每级高度不小于 10 cm，深度不小于 15 cm；上台阶前的平地上放置至少三个不同颜色物体。

`src/quadx/quadx_gazebo/world/stair_course.sdf` 由 `tools/generate_stair_course.py` 生成。场景有三级上升、三级下降，每级高 0.10 m，踏面深 0.50 m、宽 1.80 m；入口左侧有红、绿、蓝三个球体。场景几何满足上述条件。

## 早期 TROT 试验

早期 TROT 试验以倾倒、偏离通道或停滞结束。验证脚本读取 Gazebo 实际位姿、记录 CSV，并检查机身是否登顶后回到地面。达到这些条件才输出 `STAIR PASS`。

本轮为 TROT 步态增加可选的单腿摆动、踏面高度和落脚点修正；为演示脚本增加速度和中线纠偏参数。所有新控制功能在普通启动配置中默认为关闭。重心偏移试验导致平地倒退和横向漂移，已撤销。试验 15 将摆腿高度改为连续插值，并在支撑相保持足端世界高度；它仍未稳定越过第一阶。

| 试验 | 配置 | 实际停止位置与原因 |
| --- | --- | --- |
| 11 | 单腿摆动；8 cm 额外抬脚；踏面高度与落脚点修正；速度 0.25 | 进入第一阶附近，x=0.053 m，机身 z=0.308 m，横滚 −1.16 rad，倾倒 |
| 13 | 同上，速度 0.10 | x=−0.347 m，横向 y=0.457 m，越出安全通道 |
| 14 | 同上，速度 0.10，并启用中线纠偏 | x=−0.318 m，横滚 1.26 rad，倾倒 |
| 15 | 同试验 14，增加连续摆腿高度插值和支撑脚高度保持 | x=−0.389 m，横滚 −1.41 rad，倾倒 |

实测轨迹：[图](evidence/stair_trials.png)；[试验 11 日志](evidence/stair_trial11.log)、[试验 13 日志](evidence/stair_trial13.log)、[试验 14 日志](evidence/stair_trial14.log)、[试验 15 日志](evidence/stair_trial15.log)。原始位姿在同名 CSV 中。[Gazebo 倾倒画面](evidence/stair_current_failure.png)来自另一次试验，展示第一阶前的实际失败状态。

## 复现

在 WSL Ubuntu 22.04 的 `~/Mars-Escape` 中，先运行：

```bash
source /opt/ros/humble/setup.bash
source ~/gz_ros2_control_ws/install/setup.bash
source install/setup.bash
export GZ_VERSION=harmonic ROS_DOMAIN_ID=99
ros2 launch mars_robot_description mars_gazebo.launch.py \
  gui:=false spawn_x:=-1.2 trot_step_height:=0.08 \
  trot_stride_scale:=5.0 stair_single_leg:=true \
  stair_terrain_feedback:=true \
  world:=$HOME/Mars-Escape/install/quadx_gazebo/share/quadx_gazebo/world/stair_course.sdf
```

从启动输出读取 `Gazebo Transport partition` 的值，在第二个终端设置相同的 `ROS_DOMAIN_ID` 和 `GZ_PARTITION`，然后运行：

```bash
source /opt/ros/humble/setup.bash
source ~/gz_ros2_control_ws/install/setup.bash
source ~/Mars-Escape/install/setup.bash
export ROS_DOMAIN_ID=99 GZ_PARTITION=<启动输出中的值>
ros2 run mars_robot_description run_stair_demo.py \
  --confirm-course --speed 0.1 --course-correction \
  --timeout 900 --csv /tmp/stair_pose.csv
```

早期测试主要在第一阶边缘失稳，因此后续使用了上文的准静态步态。
