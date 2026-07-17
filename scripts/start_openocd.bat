@echo off
REM start_openocd.bat — 启动 OpenOCD gdbserver (后台)
REM OpenOCD 的 share/scripts 路径需要相对于脚本目录，所以 cd 到 openocd 目录

cd /d D:\tool\DevEnv\openocd_ti_1.3.1.50\bin
start "OpenOCD-GDB" openocd.exe -f "c:/Users/iwiwb/Desktop/My_M0_Proj/M0_Templant_FreeRTOS/scripts/gdbserver.ocd"
echo OpenOCD started in new window. Port 3333 should be ready in ~4 seconds.
