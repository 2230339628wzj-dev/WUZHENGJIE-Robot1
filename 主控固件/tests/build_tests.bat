@echo off
chcp 65001 >nul
cd /d "%~dp0"

rem Host tests for App/ and Modules/ logic. No hardware needed: stub_bsp.c fakes
rem the board, the real sources are compiled in, and each suite exits nonzero on
rem failure.
rem
rem Ends with "pause" so it can be double-clicked. Scripted runs should call the
rem gcc lines below directly instead of this file.

gcc -std=c99 -Wall -Wextra -O2 test_control.c stub_bsp.c ../App/launcher_tb6612.c ../App/chassis_at8236.c ../App/pusher_tb6612.c ../App/safety.c -I../App -I../BSP -o test_control.exe
if errorlevel 1 goto fail

gcc -std=c99 -Wall -Wextra -O2 test_comm_protocol.c ../App/comm_protocol.c -I../App -o test_comm_protocol.exe
if errorlevel 1 goto fail

gcc -std=c99 -Wall -Wextra -O2 test_comm_v2.c ../App/comm_protocol.c -I../App -o test_comm_v2.exe
if errorlevel 1 goto fail

gcc -std=c99 -Wall -Wextra -O2 test_comm_text.c stub_bsp.c ../App/comm_app.c ../App/comm_protocol.c -I../App -I../BSP -o test_comm_text.exe
if errorlevel 1 goto fail

gcc -std=c99 -Wall -Wextra -O2 test_link_guard.c ../App/link_guard.c ../App/comm_protocol.c -I../App -o test_link_guard.exe
if errorlevel 1 goto fail

gcc -std=c99 -Wall -Wextra -O2 test_fire_seq.c stub_bsp.c ../App/fire_seq.c ../App/feed_run.c ../App/link_guard.c ../App/launcher_tb6612.c ../App/pusher_tb6612.c ../App/chassis_at8236.c ../App/safety.c -I../App -I../BSP -o test_fire_seq.exe
if errorlevel 1 goto fail

gcc -std=c99 -Wall -Wextra -O2 test_feed_run.c stub_bsp.c ../App/feed_run.c ../App/link_guard.c ../App/launcher_tb6612.c ../App/pusher_tb6612.c ../App/chassis_at8236.c ../App/safety.c -I../App -I../BSP -o test_feed_run.exe
if errorlevel 1 goto fail

gcc -std=c99 -Wall -Wextra -O2 test_launch_mode.c ../App/launch_mode.c ../App/comm_protocol.c -I../App -o test_launch_mode.exe
if errorlevel 1 goto fail

gcc -std=c99 -Wall -Wextra -O2 test_k230_line.c ../App/k230_app.c stub_bsp.c -I../App -I../BSP -o test_k230_line.exe
if errorlevel 1 goto fail

gcc -std=c99 -Wall -Wextra -O2 test_fire_auth.c ../App/fire_auth.c ../App/comm_protocol.c -I../App -o test_fire_auth.exe
if errorlevel 1 goto fail

gcc -std=c99 -Wall -Wextra -O2 test_repeat.c ../App/repeat.c -I../App -o test_repeat.exe
if errorlevel 1 goto fail

gcc -std=c99 -Wall -Wextra -O2 test_voice_codec.c ../App/comm_protocol.c ../../ESP32_Voice_Remote/ican_frame.c ../../ESP32_Voice_Remote/voice_frame.c -I../App -I../../ESP32_Voice_Remote -o test_voice_codec.exe
if errorlevel 1 goto fail

gcc -std=c99 -Wall -Wextra -O2 test_perception.c ../App/perception.c ../App/k230_app.c ../App/comm_protocol.c stub_bsp.c -I../App -I../BSP -lm -o test_perception.exe
if errorlevel 1 goto fail

gcc -std=c99 -Wall -Wextra -O2 test_servo.c ../App/servo.c stub_bsp.c -I../App -I../BSP -lm -o test_servo.exe
if errorlevel 1 goto fail

gcc -std=c99 -Wall -Wextra -O2 test_yaw_servo.c ../App/yaw_servo.c ../App/servo.c stub_bsp.c -I../App -I../BSP -lm -o test_yaw_servo.exe
if errorlevel 1 goto fail

gcc -std=c99 -Wall -Wextra -O2 test_ballistics.c ../App/ballistics.c -I../App -lm -o test_ballistics.exe
if errorlevel 1 goto fail

gcc -std=c99 -Wall -Wextra -O2 test_yaw_stepper.c ../App/yaw_stepper.c -I../App -lm -o test_yaw_stepper.exe
if errorlevel 1 goto fail

gcc -std=c99 -Wall -Wextra -O2 test_lidar_host.c ../Modules/ydlidar_tmini.c -I../Modules -lm -o test_lidar_host.exe
if errorlevel 1 goto fail
.\test_control.exe
if errorlevel 1 goto fail
.\test_comm_protocol.exe
if errorlevel 1 goto fail
.\test_comm_v2.exe
if errorlevel 1 goto fail
.\test_comm_text.exe
if errorlevel 1 goto fail
.\test_link_guard.exe
if errorlevel 1 goto fail
.\test_fire_seq.exe
if errorlevel 1 goto fail
.\test_feed_run.exe
if errorlevel 1 goto fail
.\test_launch_mode.exe
if errorlevel 1 goto fail
.\test_k230_line.exe
if errorlevel 1 goto fail
.\test_fire_auth.exe
if errorlevel 1 goto fail
.\test_repeat.exe
if errorlevel 1 goto fail
.\test_voice_codec.exe
if errorlevel 1 goto fail
.\test_perception.exe
if errorlevel 1 goto fail
.\test_servo.exe
if errorlevel 1 goto fail
.\test_yaw_servo.exe
if errorlevel 1 goto fail
.\test_ballistics.exe
if errorlevel 1 goto fail
.\test_yaw_stepper.exe
if errorlevel 1 goto fail
.\test_lidar_host.exe
if errorlevel 1 goto fail

echo.
echo ALL F407 HOST TESTS PASSED
pause
exit /b 0

:fail
echo.
echo TEST BUILD/RUN FAILED
pause
exit /b 1
