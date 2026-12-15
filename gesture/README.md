# ME332 智能手势交互

## 双手互动模式

在当前演示机双击 `play.cmd`，等摄像头窗口显示 READY。先移开双手半秒，看到 Show both hands 后，两只手同时入镜，左右间距约半屏。下面任选一个动作，在 1.5 秒内完成。每次动作结束都要让双手离开画面再开始下一次。

| 双手动作 | Go2 的回应 |
|---|---|
| 两手同高，从两侧向中间合拍，靠近即可，无需出声 | wiggle，左右扭动两次 |
| 两手保持间距，同向横移约五分之一屏，再摆回来 | dance，侧步摆身 |
| 两手从画面下方一起竖直举高约三分之一屏 | spin，原地转一圈 |

在摄像头窗口按 Esc 退出。只识别双手轨迹，不使用麦克风，不保存视频。运行期间不接收下一条指令。原有单手模式仍使用下方入口。

此独立平地演示使用 Windows 的 `.gesture-env` 和 WSL Ubuntu-24.04 的 Gazebo Harmonic。依赖本机 `~/mars-b-test` 中的 B 款整机展开文件 `paired.urdf`、`policy.pt`、`libMe332RL.so`、Gazebo Python 绑定和渲染插件。迁移机器时需要重新准备这些依赖，确保 URDF 内网格路径有效。可用 `python play.py --preview` 单测摄像头，或在 WSL 的 gesture 目录运行 `bash play.sh --test` 依次执行三个动作。原有 ROS 2 课程场景不受影响。

本机使用 Windows 摄像头和 Ubuntu-22.04 中已有的 ~/Mars-Escape 工作区。适用于本机课程 Gazebo 仿真。原有控制器和连续任务脚本保持不变。

## 快速演示

1. 双击 preview.cmd，先让手退出画面半秒。看到 Show one hand 后伸入一只手，保持起始姿势约 0.25 秒。看到 MOVE 再做动作，在 1.20 秒进度条结束前完成并停住。整只手保持在画面内。每次识别后都移开手，再试下一次。
2. 预览成功后按 Esc 关闭，双击 gazebo.cmd。它自动启动新的 Gazebo 和 ROS 2 会话。看到 READY 后才接受列出的指令。Running 期间不会缓存手势。若窗口挡住仿真，可拖到屏幕一侧。空格取消正在采集的手势，Esc 退出预览并请求结束会话。执行中的任务可能要到下一个等待点才退出。
3. 推荐先蹲下、起立、走来、走去各一次，再取球 → 上楼 → 下楼 → 放球。短距离动作请在起点空旷区域演示，来去成对。取球后也能直接放球。若只演示楼梯，从初始站姿直接上楼即可。任务结束显示 DONE，重开即可重置场景。

| 动作 | 单手动作 | 指令 | 执行条件和效果 |
|---|---|---|---|
| 走来 | 手掌朝镜头，四指向掌心勾回再展开，连续两次，最后张开 | come | 机身前进约 30 cm |
| 走去 | 张掌左右挥别，往返约两次 | away | 机身后退约 30 cm |
| 左转 90° | 张掌向镜像画面左侧平扫一次，停住 | left | 原地向机器狗左侧转约 90° |
| 右转 90° | 张掌向镜像画面右侧平扫一次，停住 | right | 原地向机器狗右侧转约 90° |
| 站起来 | 张掌从下向上直托 | up | 平地起立 |
| 蹲下去 | 张掌由上向下直压 | sit | 平地降低机身 |
| 上楼梯 | 张掌沿斜线上扬，像引导狗向高处走 | ascend | 自动到楼梯入口并登三级，或从取球准备位上楼 |
| 下楼梯 | 张掌沿斜线向下引导 | descend | 平台解除仿真暂停，下三级台阶 |
| 取球 | 张手慢慢合拢抓住想象中的球，握住不松 | pick | 起点导航到球旁，抓取并抬起，等待上楼或放球 |
| 放球 | 从握拳开始，模拟松爪，完全张开停住 | place | 取球处或带球下楼后的平地，放下并抬离夹爪 |

竖直动作移动约画面高度三分之一，横向尽量稳定。斜向动作左右均可，横纵各移动约画面的三分之一。挥手左右摆幅合计约画面宽度三分之一。开合动作尽量保持手腕不动。走来、走去假设主人在机器狗正前方，系统没有定位主人的空间位置。

## 快速响应与避墙

- MOVE 亮起后约 0.7 至 1.2 秒判定。转向时沿水平方向一次扫过画面宽度约 1/3，停住约 0.2 秒再移出。走去要来回挥，避免单向停顿。每次只执行一个指令。
- drive.py 按 Gazebo 位姿闭环控制。平地直行速度指令上限 0.32，靠近目标或墙体时逐步降低。每次约 30 cm。左右转向以机身朝向为准，接近目标角时减速。蹲下时请先起立。
- 仿真启动先收机械臂。按 me332_course.sdf 中的 maze_walls 和 wall_simple 碰撞框检查正前或后方，沿移动方向以机身中心距墙约 47 cm 为制动阈值。转向时若中心距墙不足 40 cm 也会停止。出现 WALL STOP 可向空旷方向退回。只适用于该仿真的静态墙，无法识别临时添加的物体。
- 抓球和楼梯沿用原有控制速度和起点限制，导航要求机身距起点不超过 25 cm。远离起点后请先返回，或重新启动仿真。

## 测试与训练

- evaluate.cmd 按表中指令轮流提示，共 30 次。完成后保存 evaluation_时间.csv。每项包含目标、预测和模型最高分。idle 表示未通过判定。摄像头画面只在本机内存中处理。
- motion.py 使用 MediaPipe 的 21 个手部关键点估算掌心和四指伸展度，重采样为 32 个时刻。20 维特征输入 40 个隐藏单元的分类器。训练数据为 17,600 条程序合成时序，包含 10 种动作和静止、抖动等负例。先监督训练 1,100 步，再做 600 步基于奖励的策略梯度更新，每批抽一半难例。正确奖励 1，漏识别扣 0.35，静止误触扣 4，其他错误扣 2。强化学习用于手势分类决策，步态和抓取沿用现有控制器。
- 每 100 步在单独生成的验证集上挑选模型。policy.npz 为使用的权重，reinforced.npz 为最后一轮。training.txt 包含混淆矩阵。合成测试集与训练集使用相同动作生成规则，无法代表真人准确率。最终判定包含 0.90 分数门槛、动作方向和幅度检查。
- floor.log、local.log、mission.log 为命令级 Gazebo 测试。simulation.py 单独执行会在无界面仿真中自动跑蓝球流程。bridge.py 在 WSL 复用 me332_action、run_me332_chain 和 run_stair_demo。平台等待通过 Gazebo 暂停实现，期间整个仿真时钟冻结。
- hand.task 为 [MediaPipe Hand Landmarker](https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task) 预训练模型，SHA256 为 FBC2A30080C3C557093B5DDFC334698132EB341044CCEE322CCF8BCF3607CDE1。

## PowerShell 命令

在 ROS 目录运行，环境已安装。默认蓝球，颜色可选 blue、green、red。以下命令分别用于预览、绿色球仿真、离线测试和重训。重训会覆盖权重。

```powershell
.\.gesture-env\Scripts\python.exe gesture\camera.py
.\.gesture-env\Scripts\python.exe gesture\camera.py --execute --color green
.\.gesture-env\Scripts\python.exe gesture\test_motion.py
.\.gesture-env\Scripts\python.exe gesture\motion.py
```

如需在本机重建 Windows 环境，保留 gesture 同级目录结构。压缩包依赖本机已编译的 WSL 工作区和 gz_ros2_control_ws，不包含整个仿真项目。

```powershell
python -m venv .gesture-env
.\.gesture-env\Scripts\python.exe -m pip install -r gesture\requirements.txt
```


## 本机验证记录

打开 gestures.html 查看可打印的示意表。2026-12-14 在无界面 Gazebo 中用指令回放验证。floor.log 中前后位移各约 31 cm，蹲下机身高度 14.1 cm，起立后 29.1 cm。local.log 中抓起蓝球 6.5 cm 后在取球处放下，误差约 1 mm。mission.log 中带球上下各三级，平台暂停 5 秒，在楼梯出口平地放球，误差 7 mm，松爪后漂移 5 mm。日志沿用机械臂控制器的 GOAL PLACE 字段，此处目标为局部地面。早期尝试导航至迷宫终点时因倾斜中止，交互版采用就地放球。未测试真人十种手势的端到端成功率，也未复测红绿球和空载楼梯分支。

## 十手势版本复测

speed3.log 记录收臂后左右转向和墙前停车。四次转向绝对角度为 89.04、89.00、89.46、89.85 度。面对 x=1.20 m 的墙面，连续前行至 x=0.734 m 停车，再次执行走来后 x=0.735 m，随后成功后退和右转。pickup_final.log 记录收臂后重新抓取蓝球和原地放球，位置误差 2 mm。楼梯记录来自上版。测试采用无界面 Gazebo 指令回放，模型测试采用合成轨迹。
