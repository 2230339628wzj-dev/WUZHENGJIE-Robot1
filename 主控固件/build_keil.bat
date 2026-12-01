@echo off
chcp 65001 >nul
cd /d "%~dp0"
set "UV4=D:\Keil\UV4\UV4.exe"
if not exist "%UV4%" (
  echo 未找到 Keil UV4.exe，请修改 build_keil.bat 里的 UV4 路径
  pause
  exit /b 1
)
"%UV4%" -b "F407_Main.uvprojx" -j0 -o "MDK-ARM\build.log"
if errorlevel 1 (
  echo.
  echo 编译失败，查看 MDK-ARM\build.log
  pause
  exit /b 1
)
echo.
echo 编译成功：MDK-ARM\F407_Main\F407_Main.hex
pause
