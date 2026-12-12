# Mars Escape 验证状态与后续工作

## 2026-12-09 追加验收

Ubuntu 22.04 WSL 中安装 Gazebo Harmonic（Sim 8.16.0）与 Nav2，并从 Humble 分支以 `GZ_VERSION=harmonic` 编译 `gz_ros2_control`。修复机械臂包安装规则后，整机工作区 9 个包构建通过。无界面空场中三个控制器均 active，[机械臂 A–H 测试](evidence/arm_motion_2026-12-09.log)通过；[完整抓放测试](evidence/sample_pick_place_2026-12-09.log)中，圆柱抬升 80 mm 并保持 2 秒，随后放回、松爪、撤离均通过，日志记录的高度和平面误差均为 0.000 m。

Nav2 独立启动后 `bt_navigator` 与 `planner_server` 均 active，地图、激光、里程计和速度命令话题可见。此次未执行导航目标；现有地图也不对应空场。完整导航抓取任务和课程迷宫要求仍待实现。以下保留 2026-12-04 的历史记录。

验证日期为 2026-12-04。分支为 feature/mars-integration，环境为 Ubuntu 22.04、ROS 2 Humble 和 Gazebo Sim 8.15.0，使用本地编译的 gz_ros2_control。

## 本次复核

- 全工作区 colcon build --symlink-install 成功，9 个功能包全部返回 0。
- 新增 Python 脚本语法检查、整机 Xacro 展开和 check_urdf 通过。
- 新的无界面 Gazebo 会话内，三个控制器全部 active，机械臂 A–H 动作全部通过。
- 同一会话中运行标准圆柱抓取，结果见下方验收日志。
- 先前 GUI 演示已实测圆柱离地 80 mm 并保持 2 秒，画面已保存。本次回归使用无界面入口。

[本次完整动作结果](evidence/arm_acceptance.log)

[先前 GUI 抬升画面](evidence/sample-held.png)

## 当前功能边界

四轴运动结构、臂长、安装位置和公开五维指令保持现有约定。整机仿真内部的 arm_controller 使用七个位置接口，arm_command_guard 将第五个公开输入复制给两个从动指。这让三指在接触物体后继续接收共同目标。URDF 的两个 mimic 定义保留，未开启 guard_arm 的模型继续使用 gz_ros2_control 的 mimic 模式。仿真张开目标和初始位置采用 0.005 rad，以避开机械零位硬限位。

标准抓取演示使用指定圆柱和固定的左侧接近区域。基座姿态、样本位置和验收高度来自 Gazebo 的真实位姿查询。该流程依赖仿真状态，后续迁移到机器人需用感知和 TF 提供坐标。抓取通过摩擦和接触产生，代码没有给物体添加固定连接或瞬移抬升。

工作空间结果属于离散几何分析。原简化碰撞体漏掉部分 Go2 外壳，曾导致旧左前路径穿模。旧代表点已撤回，后续路线加入 Go2 外观网格凸包筛查，先高位转向再从机身外侧下探。CSV 和 summary.json 保留原始筛查数据，使用时应结合工作空间报告中的修订说明。

带物体时手指可能在达到自由行程目标之前接触样本。抓取程序允许这种情况，同时要求四轴位置和新鲜反馈到位，最终根据样本位姿判定抬升与保持。

## 下一步验收顺序

1. 完成放回、松爪和撤离。缓慢下降到原高度，确认样本稳定落地后逐步张开并垂直退回。
2. 固定条件连续完成五次完整抓放，逐次记录对中误差、抬升高度、两秒保持、放回位置和倾倒情况。当前尚未完成五次重复验收。
3. 对同规格圆柱做前后左右各 5 mm 的位置扰动，评估对中容差。当前尚未验证该扰动范围。
4. 在已有验收区域内提供目标坐标输入，补充路径碰撞检查，再扩展 IK 和 MoveIt 2。
5. 最后测试不同尺寸、质量、摩擦和不规则物体。当前结果只覆盖标准圆柱和平地静止站姿。

## 复现入口

两个终端均加载同一工作区环境并使用同一个 ROS_DOMAIN_ID。

```bash
cd ~/Mars-Escape
source /opt/ros/humble/setup.bash
source ~/gz_ros2_control_ws/install/setup.bash
source install/setup.bash
ros2 launch mars_robot_description mars_gazebo.launch.py gui:=true
```

从启动日志获取 Gazebo Transport partition 的值，在测试终端设置后运行：

```bash
export GZ_PARTITION='将这里替换为启动日志中的分区值'
ros2 run mars_robot_description arm_motion_test.py --confirm-clear
ros2 run mars_robot_description sample_grasp.py --confirm-clear
```

sample_grasp.py 要求起始姿态接近基准、左侧净空且使用新的仿真样本。通过后保持夹持姿态。按 Ctrl+C 停止测试发送，位置控制器保持最后目标。关闭整套仿真使用启动终端的 Ctrl+C。

[详细测试说明](arm_validation.md) · [工作空间报告](arm_workspace.md)
