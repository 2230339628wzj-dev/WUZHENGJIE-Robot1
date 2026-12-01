@echo off
setlocal
cd /d "%~dp0"
"D:\仿真软件\ST-LINK Utility\ST-LINK_CLI.exe" -c SWD UR -P Objects\LaunchSelfTest.hex -V after_programming -Rst -Run -NoPrompt
exit /b %ERRORLEVEL%