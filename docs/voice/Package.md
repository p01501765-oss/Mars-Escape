# ME332 智能语音交互 · 课程交付说明

## 先看效果

完整解压后双击 VoiceDesk 文件夹中的 VoiceDesk.exe。无需安装 Python，也不用为预览模式配置 ROS。请保留同目录的 _internal、models、sim、samples 和权重。建议解压到本机短路径，例如 D:\ME332。等待“离线模型就绪”。程序默认不开麦，不存录音。

- 点击“开始说话”或按 F2，看到“请说话”后用普通话说完整任务，停顿约一秒，等待复述。再次按 F2 并说“确认执行”。也可勾选“连续听写”先说任务再说“执行”。连续模式会持续访问所选麦克风，按 Esc 关闭。不要在连续听写时外放测试音频。
- “语音反馈”可用 Windows 中文慧慧语音朗读提示。为避免程序听到自己的声音，连续听写与语音反馈不同时开启。录音进行中再次按 F2 会丢弃本次录音。环境很吵时请使用近讲麦克风。
- 没有麦克风时，点击“导入 WAV”。samples 中有 44 段中文测试音频，文件名从 0 编号，顺序见 cases.tsv。先导入 16.wav，再导入 32.wav。预览只显示计划和对话状态，不控制机器人。也可以直接输入中文。
- 双击交付目录中的 Replay.html 可在浏览器离线查看蓝球从起点到终点的真实仿真轨迹，支持拖动进度和变速。回放来自 evidence/trajectory.csv，不是实时控制。
- 两份同名报告分别供阅读和编辑。源码在 Source 中。Mars-Escape 目录包含课程仿真源码。程序只用于仿真。

## 课堂演示脚本

| 说法或音频 | 预期效果 |
|---|---|
| 帮我拿一下小球 | 询问球色 |
| 蓝色的 → 改成红色 → 取消 | 更新计划，取消后不运动 |
| 不要往前走 / 你往后退了吗 | 拒绝下发动作 |
| 先蹲下再站起来（16.wav） | 依次降低和抬高机身 |
| 先左转然后向右转（18.wav） | 各转约 90 度 |
| 先过来再往后退（17.wav） | 沿机身方向前后各走约 30 厘米 |
| 把蓝色的球拿起来（8.wav） | 到楼梯口抓蓝球，可继续说“放下”或“上楼” |
| 拿起蓝色的球，走过台阶再放下（19.wav） | 携球上、下各三级后就地放球 |
| 把蓝色小球送到终点（12.wav） | 新场景中完成抓取、越阶、绕行、放球和收臂 |
| 好的，执行吧（32.wav） | 确认当前计划，45 秒后过期 |
| 马上停下（21.wav） | 撤销待执行计划，或中止本轮仿真 |

切换至 Gazebo 仿真前请关闭连续听写，重置已有场景。切换后需重新下达指令。仿真在第一次确认任务时启动，加载期间请留意“运行日志”。执行中不会排队接收另一项新任务。确认前应核对文字，遇到错误计划请取消。不要用口令代替即时制动，需要立即中止时按 Esc。一次仿真结束后点击“重置场景”。

## 场景与边界

普通场景通过 ROS 2 和 Gazebo 执行平地动作、前往终点、取放和楼梯。起点距原点须小于约 25 厘米才能启动取球、楼梯或前往终点。平台通过暂停 Gazebo 等待下楼。只有上楼后才能下楼。取球后可就地放下，或者带球越阶。平地动作与取球任务请分开说。避墙仅针对已知课程静态墙体。

“把某色的球送到终点”调用已有 tools/go2_rl 独立仿真，需从重置后的初始界面启动，不继承普通场景的位置。使用已有步态策略、仿真位姿和路线点，三指接触夹持。球在支撑面附近使用课程仿真设定的滚动阻力。独立场景启动后请等运行日志显示 DONE 再重置。首次使用需要取得并校验项目依赖的步态权重。语音解析不依赖网络服务。

离线中文识别可能把“球”听成“求”，直接说“蓝色的小球”通常比只说“蓝球”清晰。语音交互限于上述课程场景。没有训练全新声学模型，没有验证多人实录表现，也不支持连续任意距离控制。

## 仿真环境

已配置的演示机直接在 Windows 启动程序。新电脑需要另行准备 WSL 2、Ubuntu-22.04、WSLg、ROS 2 Humble、Gazebo Harmonic、ROS/Gazebo 桥、Nav2、ros2_control、gz_ros2_control、Gazebo Transport 13 Python 绑定及工程依赖。终点演示还需要 Eigen3、g++、pkg-config、curl、gz-sim8 和 gz-plugin2 开发库。安装包没有打包 Linux 发行版或 ROS。

先在 Windows PowerShell 输入

```powershell
wsl -d Ubuntu-22.04
```

以下操作在 Ubuntu 内执行。假定已把包内 Mars-Escape 源码复制到 ~/Mars-Escape，且完成上述依赖安装。演示机 gz_ros2_control 源版本为 ros-controls/gz_ros2_control 的 a24f1244a251c72aa74e097ac4631e1c3609a5f2，构建在 ~/gz_ros2_control_ws。已有环境无需再次编译。

```bash
source /opt/ros/humble/setup.bash
export GZ_VERSION=harmonic
source ~/gz_ros2_control_ws/install/setup.bash
cd ~/Mars-Escape
colcon build --symlink-install
source install/setup.bash
python3 -c 'import rclpy, gz.transport13, gz.msgs10, tf_transformations'
ros2 pkg prefix mars_robot_description
```

## 源码复现

在交付目录 Windows PowerShell 中使用 Python 3.12 x64。首次安装依赖需联网。Source 复用同级 VoiceDesk 的模型和音频，以下命令将它们复制到源码目录。已安装项目版的源码目录如有这两个子目录可跳过复制。

```powershell
python -m venv .voice-env
.\.voice-env\Scripts\python.exe -m pip install -r Source\requirements.txt
Copy-Item VoiceDesk\models,VoiceDesk\samples -Destination Source -Recurse -Force
Set-Location Source
$py = '..\.voice-env\Scripts\python.exe'
& $py app.py
& $py -m unittest -v test_voice
& $py speech.py samples
& $py benchmark.py
& $py benchmark.py holdout unseen
& $py benchmark.py exam finaltest
```

train.py 重新训练并覆盖权重。训练使用基础表达、同音特征和上下文多臂老虎机。baseline.py 来自原工程 tools/me332_interaction/intent.py。benchmark.py 默认读取 evidence 中存档的识别候选，逐句比较标签。synthesize.ps1 可重新合成慧慧音频，默认 cases.tsv，另两组为 -List holdout.tsv -Output unseen -Rate 1 和 -List exam.tsv -Output finaltest -Rate -1。voices.ps1 -Voice Yaoyao 或 Kangkang 使用 Windows OneCore 合成 blind.tsv。随后依次运行 noisy.py Yaoyao、noisy.py Yaoyao 15、speech.py Yaoyao、speech.py Yaoyao15、benchmark.py blind Yaoyao 和 benchmark.py blind Yaoyao15，另一音色同理。噪声测试为 15 dB 全段白噪声。音色依赖 Windows 中文语音包。

无界面仿真回放需已配置 WSL。在 Source 路径用上述 $py 执行 replay.py --task basic、carry、delivery 或 stop，每次选一个。脚本先解码 WAV，再解码确认音频，计划不符则中止。本机已保存对应日志。build.ps1 用 PyInstaller 6.22.3 打包，运行前确保 Source 目录已有 models 和 samples。运行构建会替换同级 delivery/VoiceDesk 下的构建产物。

## 模型与来源

- 中文模型 Vosk small cn 0.22，https://alphacephei.com/vosk/models/vosk-model-small-cn-0.22.zip 。下载包 SHA256 为 3AF8B0E7E0F835AE9D414CE5DF580237A3CFB08D586C9FBBB0F7FF29AD5B14BA。
- 课程项目 https://github.com/p01501765-oss/Mars-Escape ，仿真目录以 4518603 为基线。终点任务模型来源和校验见 tools/go2_rl/run.sh。语音模块与手势共用控制原理，独立保存仿真入口。报告生成脚本依赖 python-docx。
- evidence 中 basic.log、carry.log、confirmed.log 和 stop_final.log 为本机无界面测试。数值由单次运行得出。报告列出合成语音首次测试和后续回归的差别。

## 补充验收

stream_check.py 将 WAV 按 50 毫秒切块，在输入两端加入静音，并用固定随机种子叠加不同幅度的白噪声。通过替代输入流运行实际的语音起止检测和解码代码，不访问物理麦克风。18 条样例在噪声均方根为 0、120、300（16 位 PCM 幅度单位）时分别匹配 18、17、15 条。调节前在 300 条件下首条未能检测到结束，测试提前退出，不能视为完整测试的零准确率。改进后按近期安静片段估计判定阈值。该测试与报告中的 15 dB 文件测试口径不同，详见 stream_before.log 和 stream_final.log。

“请你去终点等我”可用 15.wav 与 32.wav 验证。普通导航首轮已到达终点，清理时 Gazebo 进程曾返回 -11。新版先让 ROS 启动器逐个结束子进程，再对本轮残留进程组进行清理。若仿真启动失败，请检查 WSL 环境和 ROS 依赖，点击重置场景。用语音停止会结束整个会话，不是暂停后原地继续。
复测记录见 goal_retry.log。已到达目标 (-5.875, -5.977)，结束时 Gazebo 服务端仍返回 -11，检查未发现残留 gz sim 进程。REPLAY PASS goal 表示任务到达，不代表服务端退出无报错。
