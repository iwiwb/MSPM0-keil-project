# GDB batch script: 连接 OpenOCD gdbserver，读取性能探针变量
# Usage: arm-none-eabi-gdb.exe --batch -x scripts/profile.gdb
#
# 硬件断点预算: Cortex-M0+ 只有 4 个。本脚本用 0 个断点，
# 仅在 reset halt 后读取一次变量（不是实时值，是复位值=0）。
#
# 要读运行中的值，请使用方法 2：先 continue 再 Ctrl-C 手动查看。

set pagination off
set confirm off
set print pretty on

target remote 127.0.0.1:3333

# 加载符号表（Keil 的 .axf 包含完整调试信息）
file keil/Objects/M0_Templant_FreeRTOS.axf

printf "=== Symbols loaded ===\n"

# 看看探针变量地址（用于 OpenOCD mdw 非侵入式读取）
printf "\n--- Profiling variable addresses ---\n"
info address g_prof_mahony_us
info address g_prof_mahony_max_us
info address g_prof_mahony_min_us
info address g_prof_i2c_isr_us
info address g_prof_i2c_isr_max_us
info address g_prof_frame_total_us
info address g_prof_frame_rate_hz10
info address g_prof_ready

printf "\n=== Current values (after reset = 0) ===\n"
printf "You MUST 'continue' and let the system run, then Ctrl-C to read real values.\n"

# 继续执行（进入正常运行状态）
# 注意：此时探针变量会随帧更新，但 GDB 只在 halt 时才能读到
continue
