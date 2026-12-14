@echo off
cd /d "%~dp0"
"..\.gesture-env\Scripts\python.exe" camera.py --evaluate
if errorlevel 1 pause
