@echo off
chcp 65001 >nul
cd /d "%~dp0"
python lidar_tool.py --self-test
pause
