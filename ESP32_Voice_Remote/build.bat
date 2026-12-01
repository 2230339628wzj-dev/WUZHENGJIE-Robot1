@echo off
chcp 65001 >nul
setlocal
set "CLI=D:\ESP32S3--Arduino\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"

rem 与网关同一块 N16R8：OPI PSRAM + QIO 会看门狗重启，必须 disabled + dio。
rem CDCOnBoot=cdc 让 Serial 走原生 USB（USB-Serial/JTAG），烧录后能看日志。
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
echo 编译成功。
pause