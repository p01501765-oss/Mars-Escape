# Go2 平地与带臂楼梯强化学习实验

原平地入口独立于课程场景，只使用项目的 Go2 Xacro。生成临时 URDF 时去掉传感器插件、传动配置和 ros2_control，由 Gazebo Harmonic 系统插件在平地施加仿真关节力矩。机身姿态、速度及关节状态读取自模拟器，尚未适配实测 IMU、机械臂、载球、台阶或 Nav2。原有课程启动入口保持不变。

## 起点至终点的完整演示

先在 PowerShell 进入 Ubuntu。

```powershell
wsl -d Ubuntu-22.04
```

在 Ubuntu 中运行以下命令。

```bash
cd ~/Mars-Escape
bash tools/go2_rl/run.sh mission-demo
```

默认随机选球。可在命令末尾加 red、green 或 blue。将 mission-demo 换成 mission-test 会运行 98 秒无界面仿真，并用 audit_mission.py 逐段验证同一次运行。运行目录由 Results 行给出，含颜色 ball.txt、世界副本 flat.sdf 和 50 Hz 轨迹 trajectory.csv。手动、平地及只到楼梯出口的入口仍可单独运行。

在有 /dev/dxg 的 WSL 中，mission-demo 单独启用 Mesa 软件渲染，使用 4 个渲染线程。环境变量仅对本次演示有效。若换到其他机器后希望使用系统默认渲染器，可在 Ubuntu 项目目录执行 `ME332_RENDER=auto bash tools/go2_rl/run.sh mission-demo`。场景实时倍率目标保持 1，物理步长 1 ms，策略频率 50 Hz。实际倍率受机器负载影响。

完整模式下，底座旋转与肘腕展开、折回重叠执行。肘关节参考轨迹用 0.5 秒加减速，3.45 rad 行程的峰值约 1.41 rad/s。接近球、闭合、抬升、放球前悬停及松爪保留原节奏。抓取到恢复行走约 14 秒，终点放球和收臂约 15.5 秒。其他演示入口保留原动作时序。

完整模式沿用带球越障程序。落地站稳后向南侧移，再向东沿台阶南侧通道走，绕开横墙右端，转向西抵达紫色圆盘。控制器根据 Gazebo 位姿和已知地图追踪路径，未接入 Nav2、AMCL 或相机识别。球心、机身和夹爪位姿来自 Gazebo。目标由程序随机选择，不需要键盘操作。

- phase 8–14 对应侧移、转弯和走廊行走，15 对应终点停止，16 对应放球和收臂，17 对应站立保持。
- 圆盘半径 0.4 m，表面高 0.021 m。球半径 0.015 m，在盘面静止时球心高 0.036 m。夹爪按实测球心偏移预留释放间距，悬停后松爪，再撤臂。
- 为近似滚动阻力，mission 模式对三个球使用相同的阻力矩模型。按球心与地面或圆盘表面高度差判断支撑，水平方向的角速度乘以负阻尼系数 0.00004 N·m·s，阻力矩上限为球重乘 0.25 mm。此为仿真假设，未标定真实材料。未给球施加平移力、指定位置或绑定关节，原始 world 保持不变。
- 验收包括原携球测试、运输偏差、到达终点、松爪时高度、球体留在圆盘内、收臂和站稳。松爪 0.6 秒后开始检查漂移，上限 15 mm。各项判据见 audit_mission.py。

在 Ubuntu 项目目录中可以用以下命令生成本地俯视轨迹回放。将 RUN 改为上面的 Results 路径。

```bash
python3 tools/go2_rl/replay.py RUN/trajectory.csv "$(cat RUN/ball.txt)" mission.html
```

## 随机选球与带球越障

在 Windows PowerShell 进入 Ubuntu。

```powershell
wsl -d Ubuntu-22.04
```

在 Ubuntu 启动完整演示。

```bash
cd ~/Mars-Escape
bash tools/go2_rl/run.sh carry-demo
```

每次启动从 red、green、blue 中等概率抽取一个目标，终端和运行目录内的 ball.txt 记录颜色。可在命令末尾加颜色复现指定任务。将 carry-demo 换为 carry-test 可跑 44.5 秒无界面仿真并自动验收。

1. 从右上角沿走廊前进，转向后按选中球的位置停车。目标速度上限为走廊 0.72 m/s、接近 0.44 m/s。
2. phase 4 先屈腿稳住机身，再展开机械臂。根据 Gazebo 提供的球心和机身位姿解算关节角，三指靠接触力夹持球，抬起 7.4 cm 后折回。未使用附着关节或改写球的位置。
3. phase 7 重新对齐，phase 5 以原目标速度 0.70 和 0.58 m/s 上下台阶，末段制动，phase 6 持球停车。若抬升失败或搬运中球距夹爪中心超过 35 mm，控制器停止前进，验收失败。
4. trajectory.csv 中 bx、by、bz 是球心坐标，padx、pady、padz 是夹爪中心，gap 为距离（米），elapsed 为开始抓取后的仿真秒数，f1、f2、f3 为三指实测角度（弧度）。携球时 arm_error 统计四个机械臂关节，单独检查夹指闭合和球心距离。

该模式依赖已知地图和仿真真值，未使用相机识别、Nav2 或真实机器人接口。任务结束于楼梯出口，不包含终点放球。

## ME332 带臂走廊测试

在 Windows PowerShell 中执行 `wsl -d Ubuntu-22.04`，然后在 Ubuntu 中执行以下命令。

```bash
cd ~/Mars-Escape
bash tools/go2_rl/run.sh course
```

`course` 打开手动控制，`course-demo` 自动走到台阶前，`course-test` 无界面跑 17 秒仿真并检查轨迹。使用 me332_course.sdf 和 mars_robot.urdf.xacro，起点 (0, 0)，朝向南。临时生成目录中的 flat.sdf 在 course 模式下包含完整课程地图。夹爪和机械臂由独立关节力矩环保持收拢。自动测试使用仿真位姿反馈，腿部由原平地策略控制。course 系列入口仅测试行走，携球任务使用上面的 carry 系列入口。

## 带臂上下楼梯

在 PowerShell 中运行 `wsl -d Ubuntu-22.04`，然后在 Ubuntu 运行

```bash
cd ~/Mars-Escape
bash tools/go2_rl/run.sh stairs-demo
```

要检查结果，将最后一个参数换成 `stairs-test`。它运行 23.5 秒仿真，输出目录中的 trajectory.csv 包含 50 Hz 的机身、关节和足端记录。phase 0–4 对应站立、走廊、转弯、接近、对齐，5 为越障，6 为停车。

沿用 Go2 原策略，使用仿真位姿和已知台阶坐标调整速度及横向偏差。上楼目标速度 0.70 m/s，到平台中部降至 0.58 m/s，末段提前制动，等待 0.66 秒让摆动腿落地。若足端仍未落地且机身距挡墙还有余量，再给出低速补步指令。只有四只脚都过了末级、足球中心低于 3.3 cm 且前向速度低于 0.12 m/s 才进入停车状态。未改变地形或施加机身外力。适用范围为当前地图、固定起点、空夹爪收臂。不同起步速度会改变落脚相位和停车位置。

audit_stairs.py 检查行进顺序、机身姿态、收臂误差、平台高度、各级踏面附近的足端位置及停车后最后一秒的状态。足端数据来自小腿姿态和足球中心偏移，未测量接触力。

## 平地启动

在本项目已构建的 WSL Ubuntu 22.04 工作区中执行。需要 ROS 2 Humble、Xacro、Gazebo Harmonic、gz-sim8 和 gz-plugin2 开发库、Eigen3、G++、pkg-config、curl、Python 3、NumPy、Tk、gz.transport13 和 gz.msgs10。新机器需先在工作区构建 quadx_description，带臂模式还需要 mars_arm_description 和 mars_robot_description。图形模式需要 WSLg。

```bash
cd ~/Mars-Escape
bash tools/go2_rl/run.sh keyboard
```

自动演示 demo 不接收按键。键盘模式下点击置顶的 ME332 | Go2 Keyboard 小窗口，看到 READY 后保持焦点。按住 W 时应显示 vx +0.60，也可以用鼠标按住方向按钮。若显示 Connecting to Gazebo，请等待连接。按住 W/S 前进后退，A/D 左右平移，Q/E 左右转向，Shift 配合 W 加速。松键、失焦或按空格时目标速度变为零，实际运动会减速。Esc 退出。指令超过 350 毫秒未更新时插件也会减速。不要与真实设备连接。

| 入口参数 | 行为 |
|---|---|
| test | 无界面跑 21.5 秒仿真时间并检查轨迹 |
| demo | 可视化执行相同动作，完成后保持站立，关闭 Gazebo 退出 |
| keyboard | 键盘窗口通过 Gazebo Transport 控制独立场景 |
| ros | 仅此模式用于外部 ROS 2 输入，订阅 /go2_rl/cmd_vel，消息类型 geometry_msgs/msg/Twist |
| bridge-test | 无界面通过本地 ROS 2 发布指令并验证断流停车，请在空闲 ROS 域运行 |

每次的 CSV、SDF 和 URDF 位于启动时输出的独立目录。ROS 模式使用本地回环，在不同终端设置同一空闲 ROS_DOMAIN_ID 和 ROS_LOCALHOST_ONLY=1。建议发布频率 20 Hz。未接管课程的 /cmd_vel。

## 模型和复现

采用 [Ziqi Fan 的 rl_sar 中 Go2 robot_lab 策略](https://github.com/fan-ziqi/rl_sar/tree/376d42c9b128f963ab08579762d5a216a976ce39/policy/go2/robot_lab) 和 [Go2 基本配置](https://github.com/fan-ziqi/rl_sar/blob/376d42c9b128f963ab08579762d5a216a976ce39/policy/go2/base.yaml)。[上游仓库许可证](https://github.com/fan-ziqi/rl_sar/blob/376d42c9b128f963ab08579762d5a216a976ce39/LICENSE) 为 Apache-2.0。本项目没有训练、修改或重新发布权重。首次启动从固定版本下载到用户缓存并核验 SHA-256，之后离线运行。准备脚本只读取指定模型的八个张量，其他网络结构不可直接替换。

CPU 上用 Eigen 执行 45→512→256→128→12 的 ELU 网络。顺序为右前、左前、右后、左后，每腿按髋、上腿、下腿排列。观测含机身角速度、重力投影、目标速度、关节偏差、关节速度、上次动作。策略 50 Hz，仿真步长 1 ms，关节 PD 增益 20 和 0.5，力矩限幅 23.5 N·m。外层增加速度变化限制与航向反馈，起步阶段先站稳。

## 实测

[自动运动轨迹](../../docs/evidence/go2_rl/flat.csv) · [ROS 断流停车](../../docs/evidence/go2_rl/bridge.csv) · [验收结果](../../docs/evidence/go2_rl/audit.log)

目标前进 0.65 m/s，稳定区间实测 0.733 m/s，仍有超调。第 2 到 7 秒横向净偏移 0.038 m。第 3 到 7 秒右前与左后大腿关节角相关系数约 0.77，左前与右后约 0.88。相关性用于观察协调趋势，不能代替足底接触测量。自动测试为单次运行，键盘窗口使用模拟按键另测，尚未评估真人操作体验。
