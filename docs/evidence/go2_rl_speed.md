# ME332 完整演示提速验证

绿球界面演示采样期间，现实经过 90.93 秒，仿真推进 90.32 秒，平均实时倍率 0.993。不含启动和编译。

走廊目标 0.72 m/s，上楼 0.70 m/s，下楼 0.58 m/s。控制频率和仿真步长不变。WSLg 下单独为 mission-demo 使用 4 线程 Mesa 软件渲染。机械臂同步展开和折回，夹球与松爪保持原节奏。

下表以仿真秒计。抓取包括停车、屈腿、夹球、收臂和恢复站姿。放置包括伸臂、放球、撤爪和收臂。

| 运行 | 抓取 | 放置 | 全程至收臂 |
|---|---:|---:|---:|
| GUI-green | 14.14 | 15.52 | 84.14 |
| Test-blue | 14.04 | 15.52 | 81.54 |
| Test-green | 14.14 | 15.52 | 84.14 |
| Test-red | 14.08 | 15.52 | 83.42 |

## 自动验收输出

```
GUI-green
Ball green, peak offset after lift 2.42 mm, final height 0.891 m
Feet near each tread: [['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh']]
Crossing 9.20s, final (-3.745, -3.775), max z 0.635m, peak roll/pitch 6.2/23.2 deg, max arm error 3.58 deg
PASS corridor, upright, stow, alignment, summit, treads, clear, stop, selected, close, lift, carry, fold
Release 76.72s, folded 84.14s, ball (-6.0718, -5.7581, 0.0360), radius 0.252m, drift 0.02mm
PASS held, arrived, lowered, released, settled, withdrawn, parked

Test-blue
Ball blue, peak offset after lift 1.95 mm, final height 0.884 m
Feet near each tread: [['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh']]
Crossing 6.96s, final (-3.751, -3.762), max z 0.629m, peak roll/pitch 4.6/18.3 deg, max arm error 2.87 deg
PASS corridor, upright, stow, alignment, summit, treads, clear, stop, selected, close, lift, carry, fold
Release 74.12s, folded 81.54s, ball (-6.0676, -5.7290, 0.0360), radius 0.279m, drift 0.04mm
PASS held, arrived, lowered, released, settled, withdrawn, parked

Test-green
Ball green, peak offset after lift 2.42 mm, final height 0.891 m
Feet near each tread: [['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh']]
Crossing 9.20s, final (-3.745, -3.775), max z 0.635m, peak roll/pitch 6.2/23.2 deg, max arm error 3.58 deg
PASS corridor, upright, stow, alignment, summit, treads, clear, stop, selected, close, lift, carry, fold
Release 76.72s, folded 84.14s, ball (-6.0718, -5.7581, 0.0360), radius 0.252m, drift 0.02mm
PASS held, arrived, lowered, released, settled, withdrawn, parked

Test-red
Ball red, peak offset after lift 2.13 mm, final height 0.883 m
Feet near each tread: [['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh'], ['rf', 'lf', 'rh', 'lh']]
Crossing 7.90s, final (-3.739, -3.750), max z 0.629m, peak roll/pitch 5.8/17.7 deg, max arm error 2.74 deg
PASS corridor, upright, stow, alignment, summit, treads, clear, stop, selected, close, lift, carry, fold
Release 76.00s, folded 83.42s, ball (-6.0407, -5.7423, 0.0360), radius 0.261m, drift 0.04mm
PASS held, arrived, lowered, released, settled, withdrawn, parked

```