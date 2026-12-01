@echo off
chcp 65001 >nul
cd /d "%~dp0"
where gcc >nul 2>nul
if errorlevel 1 (
    echo gcc not found. This test is optional; the PC tool self-test is enough.
    pause
    exit /b 1
)
gcc -std=c99 -Wall -Wextra -Wpedantic -O2 test_host.c ydlidar_tmini.c -lm -o test_host.exe
if errorlevel 1 pause & exit /b 1
test_host.exe
pause
