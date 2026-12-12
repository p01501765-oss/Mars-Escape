# ME332 二期方案对照和实测

## 取舍

- 以官方 SDF 的碰撞几何为准。第一道下行边缘是世界坐标 `x=-2.81 m`，由入口 `-1.35 m` 减去平台西沿的课程坐标 `1.46 m` 得到。`-2.63 m` 在平台内。
- 对比了实测支撑三角形修正、踏面内落脚、触地提前结束和 0.10 rad 前倾。组合试验的峰值绝对横滚约 1.87 rad，移除支撑重心与俯仰改动后单独复测足端方案约 2.11 rad。两种都不如之前的 0.766 rad，已撤回运动改动。保留 `--feet-csv` 与经过 Gazebo 验证的上一轮控制配置。
- 保留 20 g 质量，把可抓球直径设为 30 mm。官方原始三色目标保持原位和原尺寸。三指夹爪的安装半径为 24 mm，直接使用 90 mm 直径会超出其开口。
- AMCL 故障发生在全局重规划，旧行为树已有旋转、后退及清图恢复。官方基础 AMCL 专用参数将全局规划与积累激光回波分离，局部仍使用实时激光和 0.22 m 膨胀。实测进一步发现机器人前进数米时 `/odom` 的平移保持零。增加了仅在没有实测足接触时启用的支撑相回退，仍使用实测关节计算位移。其他 profile 的默认控制参数保持原样。

## 实验顺序和证据

| 实验 | 结果 |
| --- | --- |
| 独立下阶，足端反馈、支撑修正与前倾 | 第一阶前侧翻。见 [日志](evidence/me332_descent_measured.log) 和 [CSV](evidence/me332_descent_measured.csv) |
| 独立下阶，移除前倾和实测 CoM 项 | 第一阶前侧翻。见 [日志](evidence/me332_descent_contact.log) 和 [CSV](evidence/me332_descent_contact.csv) |
| 回到上一轮控制并记录足端 | 绝对横滚峰值 0.768 rad。最终左前脚在下一级上方约 18.0 cm，左后脚在平台上方约 24.5 cm，仅右侧两脚贴地。见 [支撑丢失图](evidence/me332_v2_support_loss.png) 和 [足端 CSV](evidence/me332_descent_v2_feet.csv) |
| 蓝球独立物理抓取 | 从入口附近预置站位起步，按视觉估计下探。先收臂抬高后转向，再用折肘过渡位避免直接扫向墙。夹爪闭合后 Gazebo 实测抬高 0.065 m，并保持 2 s。没有附着插件。见 [通过日志](evidence/me332_v2_pick5.log) |
| AMCL 阶段对照 | 第一版参数未过首个路点；近距激光过滤后过了首个路点，第二点未完成。补上里程计回退后测得 `/odom` 沿本地前向轴达到约 1.52 m，AMCL 一次位姿采样已到 `y=-2.15 m`。见 [定位采样](evidence/me332_v2_amcl4_pose.log) |
| AMCL 完整纯迷宫 | 将入南侧通道与转向目标分开后通过。Gazebo 实测终点 `(-6.154, -5.975)`，误差约 0.156 m。见 [日志](evidence/me332_v2_amcl_turn.log)、[轨迹](evidence/me332_v2_amcl_trace.png) 和 [原始位姿](evidence/me332_v2_amcl_turn.csv) |

截至目前，蓝球实抓已验证。携球行走、三阶下降的连续三次验收、终点释放仍未完成。

## 复现

- 编译：在已加载 ROS 2 Humble 和 Gazebo 控制环境的 WSL 中运行 `colcon build --symlink-install --packages-select quadx_gazebo quadx_controller mars_robot_description quadx_navigation`。
- AMCL：`ros2 launch mars_robot_description me332.launch.py profile:=basic localization:=amcl`，再运行 `ros2 run mars_robot_description run_me332_navigation.py --amcl-route --csv /tmp/me332_nav.csv`。
- 蓝球抓取：使用 `mars_gazebo.launch.py` 加载 `me332_course.sdf`，参数为 `spawn_x:=-.85 spawn_y:=-3.55 spawn_yaw:=3.14159265 stair_me332:=true`，再运行 `ros2 run mars_robot_description sample_grasp.py --confirm-clear --course-color blue`。
- 下降专项：按上一轮平台启动方式运行，在 `run_stair_demo.py --confirm-course --me332 --descent-only` 后添加 `--csv /tmp/me332_body.csv --feet-csv /tmp/me332_feet.csv`。足端 CSV 的 x、y 为台阶局部坐标，z 为脚球底面世界高度。
- 各运行终端的 `ROS_DOMAIN_ID` 与仿真一致，并设置启动日志所示的 `GZ_PARTITION`。
