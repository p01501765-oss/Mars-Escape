# Mars V4.1 机械臂基础运动验收

本流程用于 Go2 静止站立、周围无障碍物的 Gazebo 仿真。测试程序按小步发送位置目标，并等待实测反馈。运行前请观察机械臂、Go2 机身、地面与周围空间，停止发布 `/cmd_vel` 和其他机械臂命令。

## 结构与关节限制

Mars V4.1 固定在 Go2 背部。上臂和前臂的轴距各为 0.22 m，腕部长 0.08 m。三指绕夹爪轴相隔 120°，主动指带动两个倍率为 1、偏移为 0 的 mimic 从动指。

| YAML 指令顺序 | 关节 | 局部旋转轴 | URDF 位置限位（rad） |
|---|---|---|---|
| 1 | `base_joint`（J1） | +Z | −2.618 至 2.618 |
| 2 | `shoulder_joint`（J2） | +Y | −1.047 至 2.094 |
| 3 | `elbow_joint`（J3） | +Y | −2.40 至 2.40 |
| 4 | `wrist_joint`（J4） | +Y | −1.571 至 1.571 |
| 5 | `finger_joint_1`（主动指） | 局部 +Y | 0 至 0.25 |

`finger_joint_2` 和 `finger_joint_3` 的限位同为 0 至 0.25 rad。它们的状态在本地 Humble `gz_ros2_control` 下可能带 `_mimic` 后缀。Go2 的 12 轴由独立的 `joint_group_controller` 控制。

ROS 命令发往 `/arm_controller/commands`，类型为 `std_msgs/msg/Float64MultiArray`，单位为弧度。整机启动时，`arm_command_guard` 把五维命令展开为同一条位置控制消息，两个从动指和主指共享同一个受限目标。接触物体后，即使主指实际位置提前停住，两根从动指仍继续向共同目标施力。URDF 的 mimic 关系和公开的五维接口保持原样。状态反馈使用 `sensor_msgs/msg/JointState` 的 `/joint_states`。

整机仿真把张开指令限制在 0.005 rad，避免在机械零位硬限位上启动闭合。URDF 中 0–0.25 rad 的机械限位保持原值。

## 启动与执行

在启动终端中运行：

```bash
cd ~/Mars-Escape
source /opt/ros/humble/setup.bash
source ~/gz_ros2_control_ws/install/setup.bash
source install/setup.bash
ros2 launch mars_robot_description mars_gazebo.launch.py gui:=true
```

无界面回归可用 `gui:=false`。人工确认场景时优先用 GUI。等待 Go2 站稳，并确认机械臂接近水平前伸、夹爪张开，周围留有余量。当前安装中，肩轴位于 `trunk` 原点上方 0.1975 m，三段连杆零位沿 +X 伸出。绕 +Z 小幅偏航只扫过前方，围绕 +Y 的小幅负转角抬高该关节下游部分。该判断适用于当前 V4.1、水平站姿和清空的场景。

在另一个终端加载相同环境，保持相同的 `ROS_DOMAIN_ID`。确认这些条件后再运行：

```bash
ros2 run mars_robot_description arm_motion_test.py --confirm-clear
```

程序在发布前要求所有七个机械臂反馈轴（含从动指）距零位不超过 0.025 rad。已有姿态超出该范围时会退出，建议检查场景后使用新启动的仿真。单次目标步长不超过 0.025 rad，每个小步需稳定约 0.18 秒，动作终点需稳定约 0.35 秒，单步最长等待 4 秒。等待与反馈新鲜度使用单调墙钟，仿真暂停时也能超时退出。

| 步骤 | 预期现象 |
|---|---|
| A | 确认水平前伸、夹爪张开的起始姿态。 |
| B | J1 转到 +0.12 rad，从上方看向左转；随后回到起始姿态。 |
| C | J2 到 −0.12 rad，从肩部抬起下游连杆；随后返回。 |
| D | J3 到 −0.12 rad，前臂和夹爪上扬；随后返回。 |
| E | J4 到 −0.12 rad，腕部和夹爪上扬；随后返回。 |
| F | 主动指从 0 逐步到 0.15 rad，三个手指同步向内。 |
| G | 三指逐步回到 0 rad 并张开。 |
| H | 再次确认四轴和三个手指都回到起始姿态。 |

## 反馈与故障排查

```bash
ros2 control list_controllers
ros2 topic echo /joint_states --once
ros2 topic info /arm_controller/commands -v
ros2 topic info /arm_controller/limited_commands -v
```

- **控制器未启动**：`arm_controller` 和 `joint_state_broadcaster` 都应为 `active`。检查 Gazebo 是否正在运行、Launch 中控制器初始化诊断，以及两个终端的 `ROS_DOMAIN_ID` 是否一致。
- **关节不动或反馈超时**：先确认 Gazebo 未暂停。`/arm_controller/commands` 应接到 `arm_command_guard`，受限话题应接到 `arm_controller`。查看测试错误列出的实测角和目标角，并确认没有其他节点同时向机械臂发送命令。
- **夹爪不联动**：在 `/joint_states` 中对照主动指和两根从动指，检查是否存在 `_mimic` 后缀。若状态缺失或和主动指偏离，检查 `gz_ros2_control` 的加载日志和 mimic 参数。

测试过程中按 `Ctrl+C` 可立即停止发送新目标。位置控制器保持最后收到的目标。出现干涉时，在 Gazebo 暂停物理或从仿真启动终端关闭整个 Launch。超时和中断后先检查当前姿态，再决定是否重新开始。

## 带物体抓取

使用同一个整机入口，确认是平地、机身站稳、左侧净空的仿真。将启动日志中 `Gazebo Transport partition:` 后面的值带入测试终端：

```bash
export GZ_PARTITION='将这里替换为启动日志中的分区值'
ros2 run mars_robot_description sample_grasp.py --confirm-clear
```

演示生成一枚直径 26 mm、高 55 mm 的圆柱，使用已经筛查的左侧高位接近路线。悬停和下探时按 Gazebo 实测机身位姿修正目标，闭合前复查夹爪对中和样本位置。手指接触物体后允许实际角度停在自由行程目标之前。抬升后保持两秒，依据样本的 Gazebo 位姿判断通过。重复测试使用新的仿真会话。

当前脚本随后缓慢将圆柱放回原位置、松爪、等待两秒检查物体高度及平面位置，并撤离到中立姿态。2026-12-09 在 WSL 无界面 Gazebo Sim 8.16.0 中单次复测通过，日志见 [完整抓放验收](evidence/sample_pick_place_2026-12-09.log)；仍需重复试验和 GUI 录像。固定样本测试应使用默认空场及默认出生点，改变出生点后样本固定坐标不再与机械臂的已筛查路线对应。
