@echo off
set ROOT=C:\Users\iwiwb\Desktop\26diansai\M0_Templant_FreeRTOS
set MINGW=D:\tool\CLion 2026.1\bin\mingw\bin
set PATH=%MINGW%;%PATH%
"%MINGW%\gcc.exe" -std=c11 -Wall -Wextra -Werror -I"%ROOT%\Component" "%ROOT%\tests\test_gimbal_tilt_limit.c" "%ROOT%\Component\control\gimbal_tilt_limit.c" -o "%ROOT%\tests\test_gimbal_tilt_limit.exe"
if errorlevel 1 exit /b 1
"%ROOT%\tests\test_gimbal_tilt_limit.exe"
