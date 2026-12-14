# Mars-Escape
ROS 2 based Unitree Go2 Embodied AI Project

## Go2 强化学习完整演示

在 ME332 课程地图上，Go2 从起点自主行走，随机抓取三色球中的一个，收臂后携球上下台阶，绕过挡墙并在紫色终点放球。该演示采用仿真位姿和已知路径点，球由三指接触夹持。运行环境、模型来源和滚动阻力假设见 [演示说明](tools/go2_rl/README.md)。

在 Windows PowerShell 中运行 `wsl -d Ubuntu-22.04`，进入已构建的 Ubuntu 工作区后执行

```bash
cd ~/Mars-Escape
bash tools/go2_rl/run.sh mission-demo
```

将 `mission-demo` 换成 `mission-test` 可无界面验收，命令末尾可加 `red`、`green` 或 `blue` 指定颜色。查看 [提速验证](docs/evidence/go2_rl_speed.md) 或下载 [轨迹与回放](docs/evidence/ME332-speed.zip)。

## 基础部分接手入口

先阅读 [基础部分状态和验收清单](docs/basic_requirements_status.md)。目前的整机基础测试入口是
`ros2 launch mars_robot_description mars_gazebo.launch.py gui:=true`；机械臂抓放测试为
`ros2 run mars_robot_description sample_grasp.py --confirm-clear`，详细环境准备和
`GZ_PARTITION` 设置见 [机械臂测试](docs/arm_validation.md)。

整机启动支持 `world:=/path/to/world.sdf`、`spawn_x:=`、`spawn_y:=`、`spawn_z:=`、`spawn_yaw:=`；
已有地图时可加 `navigation:=true map:=/path/to/map.yaml rviz:=true` 启动 Nav2。
世界名称须为 `default`。自制 4×4 迷宫中的导航、颜色识别与抓放连续演示步骤见 [迷宫任务](docs/mission_demo.md)。

## ME332 课程地图

使用 `ros2 launch mars_robot_description me332.launch.py profile:=basic` 启动基础迷宫，使用 `profile:=bonus` 加载中央三级台阶和入口三色球。已在 Gazebo 中从起点抓取蓝球，携球上三级、下三级并导航至终点。终点释放与运输分别判定，详见 [最新验收记录](docs/ME332_交接记录.md)。

- [运行命令与交互测试](docs/ME332_运行与验收.md)
- [实测路径、球高与夹持偏差](docs/evidence/chain_support/mission_summary.png)
- [报告草稿](docs/ME332_项目报告_草稿.docx) 和 [PDF 预览](docs/ME332_项目报告_预览.pdf)

- [课程地图、运行命令与实测结果](docs/me332_official_map_run.md)
- [下阶与终点放球的联调记录](docs/me332_stair_and_goal_placement.md)
- [Gazebo 下阶调试录像](docs/evidence/me332_stairs_live.webm)

## 当前机械臂验收

Mars V4.1 已完成基础动作与标准圆柱抓取演示。构建、控制器、实际抓取证据及后续验收顺序见 [验证状态](docs/project_status.md)。运行步骤见 [机械臂测试](docs/arm_validation.md)，几何分析见 [工作空间报告](docs/arm_workspace.md)。

## ME332 摄像头手势控制

[十种手势与启动说明](gesture/README.md) · [手势图表](gesture/gestures.html) · [平地转向与停车测试](gesture/speed3.log)

Windows 侧在仓库根目录创建 `.gesture-env` 并安装 `gesture/requirements.txt`。双击 `gesture/preview.cmd` 预览识别，或用 `gesture/gazebo.cmd` 连接 Ubuntu-22.04 中已编译的仿真工作区。

## ME332 普通话自然语言交互

[安装与演示](voice/README.md) · [课程报告](docs/voice/ME332-Voice.pdf) · [实验记录](voice/evidence/) · [蓝球运送回放](docs/voice/Replay.html)

支持多步动作、追问与纠正球色、任务确认和运行中停止。可先用本地合成音频离线预览，再切换到 Gazebo 验证。
