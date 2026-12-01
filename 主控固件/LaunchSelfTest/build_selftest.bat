@echo off
setlocal
cd /d "%~dp0"
"D:\Keil\UV4\UV4.exe" -r LaunchSelfTest.uvprojx -j0 -o build.log
exit /b %ERRORLEVEL%