# ME332 带球越障记录

地图为 me332_course.sdf。蓝球为随机选球的 Gazebo 界面演示，绿色和红色为指定颜色的无界面复测。各时间均为仿真秒数。

| 颜色 | 停车抓取开始 | 携球起步 | 楼梯段开始 | 到达出口 | 楼梯段耗时 | 提起后最大偏差 | 出口球心高度 |
|---|---:|---:|---:|---:|---:|---:|---:|
| blue | 12.48 | 31.02 | 31.80 | 38.52 | 6.72 | 2.03 mm | 0.887 m |
| green | 12.80 | 31.44 | 32.30 | 38.58 | 6.28 | 1.78 mm | 0.889 m |
| red | 13.08 | 31.66 | 33.00 | 40.44 | 7.44 | 2.12 mm | 0.882 m |

## 方法

按 Gazebo 中目标球与底座的位姿计算机械臂关节角。三指施加关节力矩夹球，实际球心与夹爪中心距离由独立位姿计算。收臂后重新对齐楼梯，出口处根据脚底高度调整膝部支撑。未修改地图或绑定球体。该测试未验证视觉识别和终点放球。

## 重跑

在 PowerShell 输入 `wsl -d Ubuntu-22.04`，再执行

```bash
cd ~/Mars-Escape
bash tools/go2_rl/run.sh carry-demo
```

将 carry-demo 换为 carry-test 可自动检查轨迹，命令末尾可加 red、green 或 blue。

## 自动检查原始输出

```
Ball blue, peak offset after lift 2.03 mm, final height 0.887 m
Feet near each tread: [['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh']]
Crossing 6.72s, final (-3.748, -3.739), max z 0.621m, peak roll/pitch 6.8/18.7 deg, max arm error 2.45 deg
PASS corridor, upright, stow, alignment, summit, treads, clear, stop, selected, close, lift, carry, fold

Ball green, peak offset after lift 1.78 mm, final height 0.889 m
Feet near each tread: [['rf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh']]
Crossing 6.28s, final (-3.754, -3.699), max z 0.624m, peak roll/pitch 5.1/23.1 deg, max arm error 2.50 deg
PASS corridor, upright, stow, alignment, summit, treads, clear, stop, selected, close, lift, carry, fold

Ball red, peak offset after lift 2.12 mm, final height 0.882 m
Feet near each tread: [['rf', 'lf', 'rh', 'lh'], ['lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh']]
Crossing 7.44s, final (-3.751, -3.745), max z 0.632m, peak roll/pitch 6.7/21.8 deg, max arm error 2.20 deg
PASS corridor, upright, stow, alignment, summit, treads, clear, stop, selected, close, lift, carry, fold

```