@echo off
setlocal
cd /d "%~dp0"
set ME332_VOICE_RL=1
"..\.voice-env\Scripts\python.exe" app.py --execute
if errorlevel 1 pause
