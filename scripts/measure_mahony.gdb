# GDB 脚本：在 Mahony 解算入口设断点，测量单次运行耗时
# Usage: arm-none-eabi-gdb.exe --batch -x scripts/measure_mahony.gdb
#
# 这是最低开销的精确测量方式：
#   GDB 在 icm_mahony_solve 入口设断点→记录时间→continue→出口断点→记录时间→差值=耗时
#
# Cortex-M0+ 硬件断点限制: 最多 4 个。本脚本只用 2 个。

set pagination off
set confirm off

target remote 127.0.0.1:3333
file keil/Objects/M0_Templant_FreeRTOS.axf

printf "=== Measuring Mahony solve time ===\n"

# ⚠️  断点只能在函数边界（编译后实际地址），不能依赖行号（优化后失效）
# icm_mahony_solve 是 static 函数，可能在 .axf 中被内联或优化掉。
# 备选方案：在 icm20602_async_finish (公开函数) 处设断点。

# 清理旧断点
delete

# 断点 1: icm20602_async_finish 入口 (Mahony 开始前)
break icm20602_async_finish

# 断点 2: icm20602_async_finish 返回点附近的调用者 (Mahony 结束后)
# 由于 Mahony 在 async_finish 内部调用，更好的方式：
# 直接在 attitude_task 的 icm20602_async_finish 调用后设断点

printf "\n=== Breakpoints set. Continuing... ===\n"
printf "Run 'continue' to let the system run normally.\n"
printf "Then Ctrl-C and type 'info registers' to see PC.\n"
printf "Or use 'stepi' to single-step through Mahony.\n"
printf "\n=== For automated timing: ===\n"
printf "1. Run: continue\n"
printf "2. GDB will stop at async_finish entry\n"
printf "3. Record time: python -c \"import time; print(time.time())\"\n"
printf "4. Run: continue\n"
printf "5. GDB will stop at next async_finish entry\n"
printf "6. Time delta / frames_passed = avg frame time\n"

continue
