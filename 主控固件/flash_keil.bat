@echo off
cd /d "%~dp0"
set "CLI=D:\·ÂÕæÈí¼þ\ST-LINK Utility\ST-LINK_CLI.exe"
set "HEX=MDK-ARM\F407_Main\F407_Main.hex"

if not exist "%CLI%" (
  echo ST-LINK_CLI.exe not found. Edit CLI path in flash_keil.bat.
  pause
  exit /b 1
)
if not exist "%HEX%" (
  echo HEX not found. Run build_keil.bat first.
  pause
  exit /b 1
)

"%CLI%" -c SWD UR -P "%HEX%" -V after_programming -Rst -Run -NoPrompt
echo.
echo Check for "Verification...OK" and "Application started." above.
echo If missing, check ST-Link, SWD wiring, and board power.
pause
