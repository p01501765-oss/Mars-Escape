@echo off
cd /d "%~dp0"
"..\.gesture-env\Scripts\python.exe" camera.py --execute
if errorlevel 1 pause
