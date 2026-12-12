# ME332 任务书续做记录

本轮先处理独立下降，再验证入口识别、控制交接和基础场景。完整携球任务尚未通过。

| 验证项 | 实测结果 |
| --- | --- |
| 官方顶部平台独立下降，机械臂收拢、重心后移、机身下蹲和 20 mm 下探 | 关节反馈确认机械臂到位；第一步下降侧翻，峰值横滚绝对值 1.362 rad |
| 延长重心转移和摆动时间，增加支撑腿横滚补偿 | 停在平台边缘，左前脚未确认触地；峰值横滚绝对值 0.766 rad，仍超过 0.25 rad |
| 延后切换下降步态 | 侧翻时绝对横滚 1.628 rad。复测结果更差，已撤回此改动 |
| 台阶入口颜色识别 | Gazebo 下视相机分别识别红、绿、蓝标记，日志有像素中心和基于指定水平面的坐标估计。入口标记是固定场景物体，抓取和携球未验证 |
| 控制权交接 | 入口短测确认 `/stair/active` 接受切换，随后从 `/stair/cmd_vel` 启动步态。返回平地后的交接仍待通关验证 |
| 官方纯迷宫 AMCL | 按启动朝向初始化；成功加载地图、生成路径并开始行走，在首个路点附近重规划失败。Gazebo 实测停在 `(-0.082, -3.699)` |
| 官方纯迷宫 Gazebo 定位 | 导航通过，实测终点 `(-5.896, -5.972)`，用时约 103 s |
| 官方起点到台阶的连续交接 | Nav2 到达入口 `(-0.774, -3.715)`，原地收臂，随后启用越障控制连续完成三级上台阶并登顶。平台末端失稳，实测横滚约 −1.57 rad。此试验没有携球 |
| 构建 | `quadx_gazebo`、`quadx_controller`、`mars_robot_description` 在 WSL 下构建通过 |

[下降对比图](evidence/me332_descent_refinement.png) · [收臂实测](evidence/me332_descent_folded.csv) · [横滚补偿实测](evidence/me332_descent_balance.csv) · [三色识别](evidence/me332_entry_colors.log) · [交接短测](evidence/me332_handoff.log) · [AMCL 日志](evidence/me332_basic_amcl.log)

[纯迷宫通过日志](evidence/me332_basic_truth.log) · [起点到入口日志](evidence/me332_chain_nav.log) · [接续越障日志](evidence/me332_chain_stairs.log) · [接续越障画面](evidence/me332_chain_stairs.png)

[延后切换复测日志](evidence/me332_descent_edge.log)

分段联调时，在加分场景内依次运行 `run_me332_navigation.py --destination stairs --csv /tmp/me332_nav.csv` 和 `run_stair_demo.py --confirm-course --me332 --handoff --csv /tmp/me332_stairs.csv`。两条命令均通过 `ros2 run mars_robot_description` 启动。越障专用话题与 Nav2 速度话题分离，只有出口平地的几何位姿与机身姿态满足检查，服务才允许切回平地控制。

## 运行方式

在已加载项目安装环境的 WSL 终端启动基础或加分场景。Gazebo 真值定位和 AMCL 可分别选择。

```bash
ros2 launch mars_robot_description me332.launch.py profile:=basic localization:=gazebo
ros2 launch mars_robot_description me332.launch.py profile:=bonus localization:=gazebo
```

独立下降从官方平台起步，在两个终端使用相同的 `ROS_DOMAIN_ID`，第二个终端还要设置启动日志里显示的 `GZ_PARTITION`。

```bash
sim_share=$(ros2 pkg prefix --share quadx_gazebo)
ros2 launch mars_robot_description mars_gazebo.launch.py \
  spawn_x:=-2.32 spawn_y:=-3.76 spawn_z:=.59 spawn_yaw:=3.14159265 \
  stair_static_gait:=true stair_me332:=true world:="$sim_share/world/me332_course.sdf"
```

```bash
ros2 run mars_robot_description run_stair_demo.py \
  --confirm-course --me332 --descent-only --csv /tmp/me332_descent.csv
```

台阶控制检查机身是否回到地面上的正常站立高度，CSV 中的 z 为机身高度，地面站立约 0.27 m。步态在平台下降段记录最大横滚绝对值，只有通过完整下降且该值不超过 0.25 rad 才报告通过。
