# ME332 完整任务记录

蓝球来自随机选球的 Gazebo 界面演示，绿球和红球来自无界面指定颜色测试。每种颜色各列一次通过记录，不能据此估计长期成功率。时间均为仿真秒。

| 球 | 抓取开始 | 越障开始 | 楼梯出口 | 到达终点 | 松爪 | 收臂完成 | 球距圆心 |
|---|---:|---:|---:|---:|---:|---:|---:|
| blue | 12.48 | 31.80 | 39.14 | 70.46 | 81.00 | 90.68 | 0.256 m |
| green | 12.80 | 32.30 | 38.40 | 69.96 | 80.42 | 90.10 | 0.251 m |
| red | 13.08 | 33.00 | 42.04 | 73.90 | 84.38 | 94.06 | 0.250 m |

## 验证说明

沿用 me332_course.sdf。路线控制使用仿真位姿和已知路径点。小球采用三指接触夹持。放球时先悬停再松开，收臂后检查球心高度和到圆心的距离。为避免理想球体持续滚动，完整模式对三色球在支撑面附近加入相同的滚动阻力矩，详细假设见 README.md。没有固定球或重设球的位置。

早期测试出现过后脚未完全下台阶和放球后滚出圆盘的情况，已增加补步和释放稳定时间。蓝、绿记录来自额外补步逻辑启用前已顺利下楼的轮次。红球为增加补步后的完整复测。

## 检查输出

```
Ball blue, peak offset after lift 1.93 mm, final height 0.886 m
Feet near each tread: [['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh']]
Crossing 7.34s, final (-3.753, -3.769), max z 0.622m, peak roll/pitch 6.6/17.6 deg, max arm error 2.29 deg
PASS corridor, upright, stow, alignment, summit, treads, clear, stop, selected, close, lift, carry, fold
Release 81.00s, folded 90.68s, ball (-6.0667, -5.7530, 0.0360), radius 0.256m, drift 0.02mm
PASS held, arrived, lowered, released, settled, withdrawn, parked

Ball green, peak offset after lift 2.53 mm, final height 0.886 m
Feet near each tread: [['rf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh']]
Crossing 6.10s, final (-3.758, -3.733), max z 0.628m, peak roll/pitch 5.0/25.3 deg, max arm error 3.75 deg
PASS corridor, upright, stow, alignment, summit, treads, clear, stop, selected, close, lift, carry, fold
Release 80.42s, folded 90.10s, ball (-6.0538, -5.7553, 0.0360), radius 0.251m, drift 0.02mm
PASS held, arrived, lowered, released, settled, withdrawn, parked

Ball red, peak offset after lift 2.78 mm, final height 0.893 m
Feet near each tread: [['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh']]
Crossing 9.04s, final (-3.727, -3.699), max z 0.627m, peak roll/pitch 11.0/26.1 deg, max arm error 3.13 deg
PASS corridor, upright, stow, alignment, summit, treads, clear, stop, selected, close, lift, carry, fold
Release 84.38s, folded 94.06s, ball (-6.0556, -5.7559, 0.0360), radius 0.250m, drift 0.02mm
PASS held, arrived, lowered, released, settled, withdrawn, parked

```