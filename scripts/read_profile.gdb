# GDB: 读取 Mahony 分段耗时（最小侵入式）
set pagination off
set confirm off

target remote 127.0.0.1:3333
file keil/Objects/M0_Templant_FreeRTOS.axf

printf "=== Reading section profiling data ===\n"

# 总体
set $m_total = *(volatile unsigned int*)0x20200510
set $m_max   = *(volatile unsigned int*)0x2020050C
set $m_min   = *(volatile unsigned int*)0x20200004

# 分段
set $s_dt    = *(volatile unsigned int*)0x2020051C
set $s_zru   = *(volatile unsigned int*)0x2020052C
set $s_accel = *(volatile unsigned int*)0x20200518
set $s_grav  = *(volatile unsigned int*)0x20200524
set $s_quat  = *(volatile unsigned int*)0x20200528
set $s_euler = *(volatile unsigned int*)0x20200520

# I2C ISR
set $i_isr   = *(volatile unsigned int*)0x20200508
set $i_max   = *(volatile unsigned int*)0x20200504

# 帧率
set $f_rate   = *(volatile unsigned int*)0x202004FC
set $f_period = *(volatile unsigned int*)0x20200500

# 计算占比
set $sum_sections = $s_dt + $s_zru + $s_accel + $s_grav + $s_quat + $s_euler

printf "\n"
printf "╔══════════════════════════════════════════════╗\n"
printf "║   Mahony Solve Breakdown (273 us total)      ║\n"
printf "╠══════════════════════════════════════════════╣\n"
printf "║ §1 dt+KpKi:     %3lu us  (%2lu%%)              ║\n", $s_dt,    ($s_dt    * 100) / $m_total
printf "║ §2 ZRU detect:  %3lu us  (%2lu%%)  ← sqrtf×2   ║\n", $s_zru,   ($s_zru   * 100) / $m_total
printf "║ §3 accel norm:  %3lu us  (%2lu%%)  ← sqrtf×1   ║\n", $s_accel, ($s_accel * 100) / $m_total
printf "║ §4 gravity+PI:  %3lu us  (%2lu%%)              ║\n", $s_grav,  ($s_grav  * 100) / $m_total
printf "║ §5 quaternion:  %3lu us  (%2lu%%)  ← sqrtf×1   ║\n", $s_quat,  ($s_quat  * 100) / $m_total
printf "║ §6 atan2f×3:   %3lu us  (%2lu%%)  ← ★ BIGGEST ║\n", $s_euler, ($s_euler * 100) / $m_total
printf "╠══════════════════════════════════════════════╣\n"
printf "║ Sum sections:  %3lu us                       ║\n", $sum_sections
printf "║ Measured total:%3lu us (min:%3lu max:%3lu)  ║\n", $m_total, $m_min, $m_max
printf "║ I2C ISR:       %3lu us (max:%3lu)            ║\n", $i_isr, $i_max
printf "║ Frame:         %2lu.%lu Hz, %4lu us           ║\n", $f_rate/10, $f_rate%10, $f_period

set $total_cpu = $m_total + $i_isr
set $period_us = ($f_rate > 0) ? (10000000 / $f_rate) : 1000
set $cpu_permil = ($total_cpu * 1000) / $period_us
printf "╠══════════════════════════════════════════════╣\n"
printf "║ Attitude CPU:  %2lu.%lu%%  (%lu / %lu us)     ║\n", $cpu_permil/10, $cpu_permil%10, $total_cpu, $period_us
printf "╚══════════════════════════════════════════════╝\n"

printf "\n=== Detaching... ===\n"
detach
quit
