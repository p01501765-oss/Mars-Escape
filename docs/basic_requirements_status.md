# ME332 期末课程设计 V2 验收清单

本表按课程 PDF 的评分项组织。分值是课程权重，实测通过的子任务不能直接换算成绩。下列文件均为本地项目的测试证据。部署步骤见[运行与验收](ME332_运行与验收.md)。

| 要求 | 当前证据 | 验证边界 |
|---|---|---|
| Go2 底座 10% | [直行与转向](evidence/me332_gait_diagonal.log)，直行 1.493 m，横移 0.016 m，转角 0.825 rad | Gazebo 仿真，采用 FR+RL、FL+RR 对角交替 |
| 自设计机械臂 10% | [结构和限位](arm_validation.md)、[三维工作空间](arm_workspace.md)、[五次独立圆柱抓放](evidence/sample_pick_place_regression_2026-12-13.log) | 四个主动臂关节加三指夹爪。答辩需说明设计来源、逆运动学和实际分工 |
| 部署 Gazebo 15% | [官方地图配置](me332_official_map_run.md)，整机已在 TA 提供的 Ignition 世界转换场景运行 | ROS 2 Humble、Gazebo Harmonic、gz_ros2_control。Classic 世界未做双版本测试 |
| 自主移动导航 10% | [官方平地导航](evidence/me332_basic_truth.log)，终点误差约 0.108 m | 使用 Gazebo 真值定位。AMCL 仍有定位偏差，未计为通过 |
| 自主抓取 10% | [自制迷宫七点导航及抓放](evidence/maze_detect_grasp_2026-12-10.log)、[入口蓝球抓取](evidence/chain_support/mission.log) | 摄像头识别并投影，使用仿真目标真值校验。课程原有 90 mm 目标超出夹爪开口，彩球实验为新增的 30 mm 动态球 |
| 上下台阶 10% | [同场携球上三下三](evidence/chain_support/mission.log)、[四脚轨迹审查](evidence/chain_support/audit.log) | 每级高 10 cm、普通踏面深 32 cm、宽 85 cm。使用已知几何和 Gazebo 足端反馈。入口有三种颜色的球 |
| 自然手势 10% | [动态手势规则](../tools/me332_interaction/intent.py)、[仿真动作测量](evidence/interaction2_gazebo.log) | [模拟关键点到 Gazebo 四项动作通过](evidence/gestures_to_gazebo.log)，尚需真人在摄像头前验证 |
| 自然语音 15% | [离线中文合成音频回归](evidence/voice_synthetic.log)、[任务分发](../src/mars_robot_description/scripts/me332_action.py) | [四条合成语音触发仿真动作](evidence/voice_to_gazebo_retry.log)。已测试中文意图、同音容错和歧义拒绝，需现场麦克风测试 |
| 书面报告 10% | [Word 草稿](ME332_项目报告_草稿.docx)、[排版预览](ME332_项目报告_预览.pdf) | 采用本机课程实验报告模板。QQ 群期末模板未提供，姓名、学号、成员贡献和个人体会需由本人确认 |

[本轮交接记录与放球结果](ME332_交接记录.md)

## 复核任务

1. 在 WSL 中执行 `python3 src/quadx/quadx_controller/test/test_stair_descent.py` 检查球形脚底接触、末步姿态和理想逐级落脚。它不能替代 Gazebo 动力学测试。
2. 用 `python3 tools/check_me332_run.py docs/evidence/chain_support` 读取机身、彩球、夹爪和四脚轨迹，输出实测曲线和每只脚触及的踏面。连续成功需同时检查完整日志中的释放结果。
3. 执行 `python tools/me332_interaction/test_interaction.py` 核验自然语言和模拟手势轨迹。在本机真人测试时优先用预览模式，确认意图后再在空场开启执行模式。
4. 若用于课程展示，应保留失败测试与成功测试的区别。报告和复现说明包含仿真真值、模型尺寸及物理步长的假设。
