@echo off
cd /d "%~dp0"
start "Arm UI Server" /min powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0tools\start_arm_ui.ps1"
