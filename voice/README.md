# ME332 普通话交互

[实验报告 PDF](../docs/voice/ME332-Voice.pdf) · [可编辑报告](../docs/voice/ME332-Voice.docx) · [实测轨迹回放](../docs/voice/Replay.html) · [测试记录](evidence/)

## 从仓库运行

使用 Windows x64 和 Python 3.12，在仓库根目录打开 PowerShell。首次安装会下载依赖和 Vosk 中文模型并校验 SHA256。之后可离线预览。已有模型压缩包可通过 -Archive 传入绝对路径。

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\voice\setup.ps1
.\.voice-env\Scripts\python.exe voice\app.py
```

按 F2 说“先蹲下再站起来”，等待复述后再按 F2 说“执行”。也可依次导入 samples 下的 16.wav 和 32.wav。预览不启动 ROS。点击重置场景后可以切换到 Gazebo 仿真。运行实时仿真需要预先配置 WSL Ubuntu-22.04、ROS 2 Humble 和 Gazebo Harmonic，并在 ~/Mars-Escape 构建本仓库。完整说明见[交付包操作手册](../docs/voice/Package.md)。手册中的 Source 对应本仓库的 voice，仓库运行无需手动复制音频。

## 复现实验

```powershell
Set-Location voice
$py = '..\.voice-env\Scripts\python.exe'
& $py -m unittest -v test_voice
& $py benchmark.py
& $py benchmark.py exam finaltest
```

训练使用 train.py，会覆盖本地权重。278 条合成语音回归中匹配 269 条，部分样本用于调试，未测真人准确率。常规导航到终点后曾观察到 Gazebo 退出码 -11，详情见操作手册末尾。下载 Replay.html 后用浏览器打开可离线查看轨迹。

## 构建免安装版

在仓库根目录运行以下命令。构建结果位于 delivery/VoiceDesk。仓库不包含已打包的 Windows 运行库或第三方声学模型。

```powershell
.\.voice-env\Scripts\python.exe -m pip install pyinstaller==6.22.3
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\voice\build.ps1
```
