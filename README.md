# Mars-Escape
ROS 2 based Unitree Go2 Embodied AI Project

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
