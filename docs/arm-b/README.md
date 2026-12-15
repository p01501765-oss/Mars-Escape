# Mars Arm B 火星科考机械臂

![整机模型](Go2-B.png)

[机械臂细节](Mars-Arm-B.png) · [Gazebo 抓取及上下台阶](Go2-B-grasp-stairs.mp4) · [完整蓝球任务](Go2-B-full.mp4)

B 款采用白色分段外壳、橙色关节环和黑色三指夹爪。模型保留原版关节、惯量、碰撞几何及指腹接触面。录像采用跟随视角，演示副本调低了墙的显示高度，碰撞几何保持原样。

## 测试记录

在 WSL Ubuntu 24.04 和 Gazebo Harmonic 中，用独立 Xacro 环境和项目的 RL 插件运行。最终版红绿蓝球各测一次，均通过完整任务。这三次测试不能代表长期成功率。早期版本和原版曾出现后脚停在末级台阶的情况。此轮未验证完整 ROS 2 Humble 启动流程。

| 无界面测试 | 至收臂的仿真时间 | 放球后距圆心 |
|---|---:|---:|
| [蓝球](blue.log) | 81.10 s | 0.253 m |
| [绿球](green.log) | 82.16 s | 0.258 m |
| [红球](red.log) | 82.90 s | 0.247 m |

## 使用

网格已随包提供。在配置好的 ROS 2 Humble 工作区根目录运行以下命令。

```bash
colcon build --packages-select mars_arm_description
source install/setup.bash
bash tools/go2_rl/run.sh mission-demo blue
```

需要重建外壳时运行 `python3 tools/build_mars_shell.py`。在同一环境分别展开原版和新版整机模型后，可运行 `python3 tools/check_mars_shell.py original.urdf candidate.urdf` 对比非外观参数、可视部件数量并检查网格文件。
