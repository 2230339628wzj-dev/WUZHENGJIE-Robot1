@echo off
chcp 65001 >nul
setlocal
set "CLI=D:\ESP32S3--Arduino\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"
rem 这块板子只接了原生 USB：CDCOnBoot 必须是 cdc，否则 Serial 输出走 UART0，COM 口全是 0 字节。
set "FQBN=esp32:esp32:esp32s3:FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,PSRAM=disabled,CDCOnBoot=cdc,USBMode=hwcdc,FlashMode=dio,CPUFreq=240,UploadSpeed=512000"
set "PORT=%~1"

if "%PORT%"=="" (
  echo 用法: upload.bat COM3
  echo 先在设备管理器确认 ESP32 的 COM 口。
  pause
  exit /b 1
)

"%CLI%" upload -p %PORT% --fqbn "%FQBN%" "%~dp0"
if errorlevel 1 (
  echo 上传失败：检查 COM 口、驱动、BOOT/RESET。
  pause
  exit /b 1
)

rem 原生 USB（USB-Serial/JTAG）上传后，esptool 的 "Hard resetting via RTS pin"
rem 并不会真正复位芯片，固件会停在下载模式（无日志、不广播）。
rem 用 stub 的 watchdog 复位真正启动应用；没有 esptool 就手动按一下 RST。
set "ESPTOOL=C:\Users\wzj\AppData\Local\Arduino15\packages\esp32\tools\esptool_py\5.2.0\esptool.exe"
if exist "%ESPTOOL%" (
  "%ESPTOOL%" --chip esp32s3 --port %PORT% --after watchdog-reset read_mac >nul 2>&1
  echo 已用 watchdog 复位启动应用。
) else (
  echo 未找到 esptool，请手动按一下 RST 启动应用。
)
echo.
echo 上传成功。
pause
