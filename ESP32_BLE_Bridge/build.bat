@echo off
chcp 65001 >nul
setlocal
set "CLI=D:\ESP32S3--Arduino\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"
set "FQBN=esp32:esp32:esp32s3:FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,PSRAM=disabled,CDCOnBoot=cdc,USBMode=hwcdc,FlashMode=dio,CPUFreq=240,UploadSpeed=512000"

if not exist "%CLI%" (
  echo 未找到 arduino-cli: %CLI%
  echo 请修改本脚本里的 CLI 路径，或直接用 Arduino IDE 编译。
  pause
  exit /b 1
)

"%CLI%" compile --fqbn "%FQBN%" "%~dp0"
if errorlevel 1 (
  echo 编译失败。
  pause
  exit /b 1
)
echo.
echo 编译成功，输出在 build 目录。
pause
