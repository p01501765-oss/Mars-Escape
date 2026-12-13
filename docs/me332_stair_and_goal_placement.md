# ME332 下阶与终点放球联调

携球连续越障已在课程场景中完成。最新的[任务记录和验收结果](ME332_交接记录.md)单独列出运输、放球和失败重试。以下保留前期测试过程。

## 先复核了两个故障

- 官方平台的第一道下行边缘是世界坐标 x=-2.81 m、课程局部 x=1.46 m。旧轨迹在左前脚抬起时已经丢掉左后支撑。左后脚最后离平台约 24.5 cm，单独延长摆动腿无法解决这个状态。
- 抓取脚本之前在提起球后结束。放球需要重新确认球还在夹爪里，再计算球心到目标地面的运动，并用物体位姿验证结果。

## 下降试验

| 试验 | 结果 |
| --- | --- |
| 支撑脚接地补偿 | 最大绝对横滚 0.099 rad，稳住了三条支撑腿。右前脚底已越过棱边，但仍距下一级约 13.5 cm。[机身 CSV](evidence/me332_descent_support_v1.csv) · [足端 CSV](evidence/me332_descent_support_v1_feet.csv) |
| 连续 Gazebo 位姿与提前支撑保护 | 连续位姿能看到失去支撑，提前暂停的版本在重获接触前触发停机。峰值约 0.767 rad。[日志](evidence/me332_descent_support_early_launch.log) · [机身 CSV](evidence/me332_descent_support_early.csv) |
| 限制右前脚前伸，棱边目标余量 0.06 m | 右脚最后停在棱边前 13 mm，峰值 0.292 rad，未完成下降。[机身 CSV](evidence/me332_descent_reach_limit.csv) · [足端 CSV](evidence/me332_descent_reach_limit_feet.csv) |
| 棱边目标余量 0.10 m | 右脚越过棱边，另外三只脚均贴住平台，最大绝对横滚 0.097 rad；右前脚离下一踏面仍约 11.4 cm。[机身 CSV](evidence/me332_descent_reach_clear.csv) · [足端 CSV](evidence/me332_descent_reach_clear_feet.csv) |
| 三脚承重时主动降低机身 | 机身降至约 0.506 m，最大绝对横滚 0.098 rad；两只前脚都失去触地，保护停机。[机身 CSV](evidence/me332_descent_crouch.csv) · [足端 CSV](evidence/me332_descent_crouch_feet.csv) |

保留方案从 0.10 m 棱边余量与支撑脚接地补偿开始。通过 `stair_support_recovery:=true` 启用，使用普通位姿采样复现。连续位姿诊断可以另加 `run_stair_demo.py --live-pose`。前后腿不同比例下蹲的试验再次丢失左侧支撑，已撤回。正式验收仍以三阶下降及峰值横滚不高于 0.25 rad 为准。

整理后的代码在 Gazebo 复跑，峰值绝对横滚 0.099 rad。停机时三条支撑腿仍在 0.30 m 平台上，右前脚越过第一道棱边，脚底高 0.317 m，距离 0.20 m 的踏面约 11.7 cm。控制器等待触地失败，自动测试随后报告停滞。[机身 CSV](evidence/me332_descent_retained.csv) · [足端 CSV](evidence/me332_descent_retained_feet.csv) · [控制器日志](evidence/me332_descent_retained_launch.log) · [前后对比图](evidence/me332_descent_support_comparison.png)

依据 URDF，膝关节最伸直角度是 −0.838 rad，两段腿长均为 0.213 m，因此大腿关节到足端中心的最大距离约 0.389 m。按复跑停机位姿估算，若右前脚维持实测水平位置并直接降到踏面，需要约 0.47 m 的前腿伸展。后续下降需要在迈腿之前协调机身位置和踏面落点。

右前脚越过棱边后将机身前移 3.5 cm 的试验把悬空距离降至 4.5 cm，峰值绝对横滚 0.096 rad。实际 `rf_lower_leg_joint` 停在 −0.83776 rad，等于 URDF 的膝关节伸展限位。[足端 CSV](evidence/me332_descent_shift_feet.csv) · [机身 CSV](evidence/me332_descent_shift.csv) · [关节反馈](evidence/me332_descent_shift_joint_states.yaml)

将指令前移量增至 7.5 cm，并向对侧支撑脚移 3 cm，右前脚距下一级踏面缩短到 2.8 cm，峰值绝对横滚是 0.094 rad。实测机身前进约 8.5 cm，三条支撑腿在控制器报落脚失败时仍踩住平台。[足端 CSV](evidence/me332_descent_inward_feet.csv) · [机身 CSV](evidence/me332_descent_inward.csv) · [悬空距离与横滚对比图](evidence/me332_descent_reach_progress.png)

在这个方案上让机身在落脚前再向下移动 4 cm，会导致右后脚先失去支撑并侧翻。已撤回这项下压改动。[日志](evidence/me332_descent_inward_lower.log) · [足端 CSV](evidence/me332_descent_inward_lower_feet.csv)

将指令前移增至 13 cm、侧移至 5.5 cm 后，右前脚距踏面仅约 1.3 cm，峰值绝对横滚 0.102 rad，其余三脚仍踩住平台。控制器报未触地后结束验证并保存数据。[机身 CSV](evidence/me332_descent_forward.csv) · [足端 CSV](evidence/me332_descent_forward_feet.csv) · [控制器日志](evidence/me332_descent_forward_launch.log)

在 13 cm 前移和 5.5 cm 侧移的基础上，缩短棱边余量到 8 cm 的试验仍未触地，脚底距离踏面约 2.1 cm。棱边余量恢复为 10 cm。[足端 CSV](evidence/me332_descent_close_feet.csv) · [控制器日志](evidence/me332_descent_close_launch.log)

将 Gazebo 模型的膝关节限位纳入下阶摆动腿逆解后，右前脚停在踏面上方约 3.9 mm，其余三脚仍在平台上，峰值绝对横滚 0.101 rad。控制器仍报触地失败。随后测试将摆动脚向中线收 3 cm，支撑恢复失败并停机，已撤回该项改动。[机身 CSV](evidence/me332_descent_knee.csv) · [足端 CSV](evidence/me332_descent_knee_feet.csv) · [控制器日志](evidence/me332_descent_knee_launch.log) · [后续实测试录像](evidence/me332_stairs_live.webm)

从课程起点进入调试使用 `ros2 launch mars_robot_description me332.launch.py profile:=bonus stair_support_recovery:=true`。单测下降可直接从平台生成。先启动仿真，再在同一 ROS 与 Gazebo 环境的另一终端运行验证脚本，`GZ_PARTITION` 取仿真启动日志中的值。

```bash
world="$(ros2 pkg prefix --share quadx_gazebo)/world/me332_course.sdf"
ros2 launch mars_robot_description mars_gazebo.launch.py \
  world:="$world" spawn_x:=-2.32 spawn_y:=-3.76 spawn_z:=0.59 \
  spawn_yaw:=3.14159265 stair_static_gait:=true stair_me332:=true stair_support_recovery:=true
```

```bash
ros2 run mars_robot_description run_stair_demo.py --confirm-course --me332 \
  --descent-only --timeout 200 --csv /tmp/me332_descent.csv \
  --feet-csv /tmp/me332_descent_feet.csv
```

## 终点放球

`sample_grasp.py --confirm-clear --place-at-goal blue` 接续已夹住的蓝球。它检查终点站位、球与夹爪的距离及夹爪反馈。下放会补偿实测的球心与夹爪偏差。释放后检查球落地高度、位置误差以及撤臂后的位移。

终点附近的首次实测抓起了蓝球并移动到放球点，但释放前球底仍距地约 22 mm，被当时的贴地检查拦住。[抓取](evidence/me332_goal_fixture_v2_pick.log) · [下放](evidence/me332_goal_fixture_v2_place.log)

另一次测试球在夹持保持后滑脱，程序拒绝执行释放。独立终点试验将蓝球和机器狗在启动时放在终点附近，以便定位释放动作。单独的测试 SDF 在目标附近加入小托台，放球点在旁边的地面。正式课程地图没有托台。

托台试验中机械臂完成抓取、下放与松爪，但球在松爪后滚动约 0.33 m。最终球心高度 0.036 m，正好对应终点圆盘顶面 0.021 m 加球半径 0.015 m。目标高度因此改按终点圆盘顶面计算。[释放失败日志](evidence/me332_goal_pedestal_settle_pick.log)

按圆盘顶面调整后，终点独立试验通过。蓝球从托台真实抓起并抬升 65 mm，在距圆盘约 4 mm 处释放。撤臂后球心为 `(-6.164, -5.762, 0.036)` m，放置误差与松爪后漂移均为约 11 mm。[通过日志](evidence/me332_goal_marker_release_pick.log) · [Gazebo 画面](evidence/me332_goal_placement.png)

终点独立试验以 `(-6, -6)`、朝西生成机器狗。将测试世界中的蓝球设在 `(-6.09, -5.81, 0.065)`，在其下方加入顶面高 0.05 m、半径 0.014 m 的固定托台。启动后执行 `ros2 run mars_robot_description sample_grasp.py --confirm-clear --course-color blue --place-after-pick-at-goal --ball-surface-z .05`。该试验同时验证物理夹持和终点落地。正式任务的场景文件中没有测试托台。

从楼梯出口起步的导航使用 `run_me332_navigation.py --from-stair-exit --csv /tmp/me332_exit.csv`。第一次测试卡在出口处的转弯，后续一次卡在 Nav2 生命周期配置。加入 `--startup-timeout` 后，独立测试确认缺少地图服务时能在设定时限后退出并打印服务名。整个从入口取球、越障、导航到终点并放球的任务仍需验证。

## 四足步态对照

当前下降依次摆动右前、左前、右后和左后脚。实测停滞发生在落脚和承重交接处。单腿抬起后，预设移重心轨迹一度使其他支撑脚离地。右前膝也曾停在伸展限位，无法继续把足端放低。

公开的 ANYmal 方法在抬腿前联合检查落脚点、三足支撑下的机身姿态和关节可达范围。执行时确认预期触地状态，再按实测足端重新规划下一步。课程场景可直接用已知踏面和 Gazebo 接触反馈实现这套检查。[ETH Zurich 论文](https://www.research-collection.ethz.ch/server/api/core/bitstreams/3e37a431-d6b9-458f-aad4-9348891eb498/content) · [ANYmal 楼梯演示，5:09 起](https://www.youtube.com/watch?v=zXbb6KQ0xV8&t=309s)

Go2 Edu 的实机研究中，坡面保持周期性对角小跑。下楼时减小后腿抬脚高度，由前腿承担更多过渡支撑。课程仿真下一步可用前脚触地承重作为后脚抬起的条件，并同步记录四脚触地时序和机身姿态。[Go2 Edu 实机研究](https://journals.sagepub.com/doi/10.1177/17298806261477177)

## 2026-12-13 平地步态与台阶衔接复测

平地 `TROT` 原接触表只有两条左腿的行包含摆动相。现在按右前与左后、左前与右后两组对角足交替摆动，每组之间插入四足支撑。支撑脚根据机身速度做反向步进，摆动脚走连续的抬落轨迹。姿态补偿只用于实际关节指令，避免姿态修正写回步态轨迹并逐帧积累。

- Gazebo 平地实测直行 1.493 m，横向漂移 0.016 m，最大横滚 0.032 rad。四只脚各自抬离地面约 2.7–3.3 cm。原地转向 0.825 rad，平面位移约 4 mm。另一次同条件录制包含直行和转向。[Gazebo 录像](evidence/me332_gait_diagonal.webm) · [接触时序与足端高度](evidence/me332_gait_diagonal.png) · [日志](evidence/me332_gait_diagonal.log) · [逐帧 CSV](evidence/me332_gait_diagonal.csv)
- 新平地步态从官方起点导航到入口实测位置 `(-0.744, -3.732)`。完成收臂和控制权交接后依次经过三级上行踏面，登顶时机身高度 0.556 m。[导航日志](evidence/me332_gait_handoff_nav.log) · [上阶与登顶日志](evidence/me332_gait_handoff.log)
- 新增可选参数 `stair_contact_planner:=true`。下阶按实测三只支撑脚选机身位置，检查摆动前后的关节伸展范围，并在几何触地稳定后切换到下一条腿。平台单测确认四只脚各换步两次。第一次踏向下一阶时，右前脚仍距踏面 6.6 cm，左前脚离开平台约 3.7 cm，只有两条后腿保持接地，最终停止。扩大机身位移的两个版本发生侧倾，已撤回。新算法仍为可选测试，三级下降尚未通过。[最终单测日志](evidence/me332_gait_stairs_descent_height.log) · [足端 CSV](evidence/me332_gait_stairs_descent_height_feet.csv)

从官方起点复测时，启动 `ros2 launch mars_robot_description me332.launch.py profile:=bonus stair_contact_planner:=true`。在同一 `ROS_DOMAIN_ID` 和 `GZ_PARTITION` 下，运行 `ros2 run mars_robot_description run_me332_navigation.py --destination stairs --csv /tmp/me332_nav.csv`，到达入口后用 `ros2 run mars_robot_description run_stair_demo.py --confirm-course --me332 --handoff --live-pose --feet-csv /tmp/me332_feet.csv --timeout 300` 切换控制并记录实测脚位。

### 下阶接触与髋关节校准

- 平台边缘在路线坐标 x=1.460 m。上次停步时右前脚球心横坐标为 1.4694 m，脚底高度 0.29765 m。用半径 0.020 m 计算棱角支撑高度为 0.297653 m。按水平位置直接选踏面会误报约 98 mm 的离地距离。修正后，脚压住棱角时能继续支撑，向下换阶需越过边沿至少一个脚掌半径并稳定触地。[原始脚位](evidence/me332_gait_stairs_descent_close_stance_feet.csv)
- 修正接触后右后脚完成换步，但两前脚在换左后脚时滑出平台，机身前翻。第二轮缩小左右间距，仍出现前翻。两次均未通过。[第一次](evidence/me332_gait_stairs_descent_edge_contact.log) · [第二次](evidence/me332_gait_stairs_descent_balance.log)
- 下阶规划器改用模型的髋关节中心间距 0.3868 × 0.093 m，并将准备落脚点移到边沿前 75 mm。保留原平地和上楼的逆运动学参数。控制器可通过 /stair/fault 将失败原因直接写入测试日志。
- 在仓库根目录执行 python3 src/quadx/quadx_controller/test/test_stair_descent.py 可检查棱角接触高度和理想运动下四只脚的逐级落点。动力学稳定性单独用 Gazebo 检验。

### 下阶换腿与出口检查

1. 校准后，四脚首轮实测纵向位置与控制器指令一致到毫米位。[校准测试](evidence/me332_gait_stairs_descent_hip_feet.csv)
2. 前脚向更深处探阶并保持前髋高度。右前脚先在 20 cm 踏面建立支撑。[首次触地](evidence/me332_gait_stairs_descent_shin_reach_controller.log)
3. 前腿越过两级后，后腿再越过第一级，为向后弯曲的小腿留出空间。双前脚踩到地面后，等待后脚从 20 cm 踏面下至 10 cm，再允许前脚向前。[两前脚落地](evidence/me332_gait_stairs_descent_tread_controller.log)
4. 随后一次测试到达最后一次后腿换步。左后脚仍在摆动时机身已降至 24.5 cm，左前脚离地 4.1 cm。修改后先按 32.5 cm、31.5 cm、30.5 cm 顺序选取能满足关节范围的机身高度，四脚落地后才恢复平地高度。[末步失败日志](evidence/me332_gait_stairs_descent_follow.log)
5. 出口要求路线坐标 x ≥ 2.42 m，四脚都越过最后一条棱角至少 2 cm，脚底到地面的距离均小于 6 mm，保留原有高度检查及最大横滚 0.25 rad 限制。测试用 Gazebo 位姿和已知台阶尺寸估算支撑，未使用物体瞬移。

仅复测下阶时，在 WSL 中加载 ROS 2、gz_ros2_control 和项目的 install/setup.bash，两个终端使用同一个 ROS_DOMAIN_ID。先启动仿真，再把启动日志的 Gazebo Transport partition 设为第二终端的 GZ_PARTITION。

~~~bash
ros2 launch mars_robot_description mars_gazebo.launch.py gui:=false \
  spawn_x:=-2.32 spawn_y:=-3.76 spawn_z:=.59 spawn_yaw:=3.14159265 \
  stair_static_gait:=true stair_me332:=true stair_contact_planner:=true \
  world:="$(ros2 pkg prefix --share quadx_gazebo)/world/me332_course.sdf"

ros2 run mars_robot_description run_stair_demo.py --confirm-course --me332 \
  --live-pose --descent-only --timeout 650 --feet-csv /tmp/feet.csv --csv /tmp/base.csv
~~~

### 三级下行单测通过（2026-12-13）

Gazebo 在官方地图的自建台阶上从平台出发，机械臂收起。启用 stair_contact_planner，控制器依靠仿真位姿和已知踏面几何规划，不代表未知台阶感知能力。一次完整下行的结果为 STAIR PASS，机身起始高度 0.555 m，最终高度 0.258 m，出口路线坐标 2.425 m，最大横滚绝对值 0.100 rad，最大俯仰绝对值 0.210 rad。逐脚检查 4287 个样本，四脚都依次到达 30、20、10、0 cm。四脚都越过出口且离地误差小于 4 mm 的最长连续记录为 94 个样本。仅验证平台到出口，尚未与上行和终点放球串联复测。

[实测轨迹加速回放](evidence/me332_gait_stairs_descent_exit.webm)使用记录的机身和脚底坐标，膝盖由腿长和姿态估算，省略机械臂和偏航，按每四个样本取一帧播放。[高度与姿态曲线](evidence/me332_gait_stairs_descent_exit.png) · [通过日志](evidence/me332_gait_stairs_descent_exit.log) · [逐脚指令与落地记录](evidence/me332_gait_stairs_descent_exit_controller.log) · [脚底坐标](evidence/me332_gait_stairs_descent_exit_feet.csv) · [机身坐标](evidence/me332_gait_stairs_descent_exit.csv)
