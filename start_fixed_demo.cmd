@echo off
setlocal
title LeArm Fixed Position Demo
set "PYTHON=%~dp0.venv\Scripts\python.exe"
set "PYTHONW=%~dp0.venv\Scripts\pythonw.exe"
if not exist "%PYTHON%" goto setup
"%PYTHON%" -c "import tkinter, PIL, serial, ultralytics" >nul 2>&1
if errorlevel 1 goto setup
start "" "%PYTHONW%" "%~dp0robot\fixed_demo_control.pyw"
exit /b 0
:setup
echo Run setup.cmd and setup_yolo.cmd first.
pause
exit /b 1
