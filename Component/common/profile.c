/**
 * @file    profile.c
 * @brief   运行时性能探针实现。
 */

#include "common/profile.h"
#include <stdio.h>     /* snprintf */
#include <string.h>    /* size_t */
#include <limits.h>    /* UINT32_MAX */

/* ═══════════════════════════════════════════════════════════════════════
 *  全局探针变量定义（volatile：GDB/OpenOCD 可实时读取）
 * ═══════════════════════════════════════════════════════════════════════ */
volatile uint32_t g_prof_mahony_us       = 0;
volatile uint32_t g_prof_mahony_max_us   = 0;
volatile uint32_t g_prof_mahony_min_us   = UINT32_MAX;
volatile uint32_t g_prof_i2c_isr_us      = 0;
volatile uint32_t g_prof_i2c_isr_max_us  = 0;
volatile uint32_t g_prof_frame_total_us  = 0;
volatile uint32_t g_prof_frame_rate_hz10 = 0;
volatile bool     g_prof_ready           = false;

/* Mahony 分段耗时 */
volatile uint32_t g_prof_sect_dtconv    = 0;
volatile uint32_t g_prof_sect_zru       = 0;
volatile uint32_t g_prof_sect_accel     = 0;
volatile uint32_t g_prof_sect_gravity   = 0;
volatile uint32_t g_prof_sect_quat      = 0;
volatile uint32_t g_prof_sect_euler     = 0;


void profile_init(void)
{
    /* 验证 SysTick 已配置（FreeRTOS 启动后 LOAD 非零） */
    if (SysTick->LOAD == 0U) {
        g_prof_ready = false;
        return;
    }

    g_prof_mahony_us       = 0;
    g_prof_mahony_max_us   = 0;
    g_prof_mahony_min_us   = UINT32_MAX;
    g_prof_i2c_isr_us      = 0;
    g_prof_i2c_isr_max_us  = 0;
    g_prof_frame_total_us  = 0;
    g_prof_frame_rate_hz10 = 0;
    g_prof_ready           = true;
}


void profile_update_mahony(uint32_t elapsed_us)
{
    g_prof_mahony_us = elapsed_us;
    if (elapsed_us > g_prof_mahony_max_us) {
        g_prof_mahony_max_us = elapsed_us;
    }
    if (elapsed_us < g_prof_mahony_min_us) {
        g_prof_mahony_min_us = elapsed_us;
    }
}


void profile_update_isr(uint32_t elapsed_us)
{
    g_prof_i2c_isr_us = elapsed_us;
    if (elapsed_us > g_prof_i2c_isr_max_us) {
        g_prof_i2c_isr_max_us = elapsed_us;
    }
}


char *profile_get_summary(char *buf, size_t size)
{
    if (buf == NULL || size == 0) {
        return buf;
    }

    /* 计算 CPU 占用率（千分比）：mahony_us / 1000µs */
    uint32_t cpu_load_permil = 0;
    if (g_prof_frame_rate_hz10 >= 10) {
        /* 帧周期 = 1e6 / frame_rate_hz10*10 (µs) */
        uint32_t period_us = 10000000U / g_prof_frame_rate_hz10;
        if (period_us > 0) {
            uint32_t total_per_frame = g_prof_mahony_us + g_prof_i2c_isr_us;
            cpu_load_permil = (total_per_frame * 1000U) / period_us;
        }
    }

    (void)snprintf(buf, size,
        "M:%4lu/%4lu/%4lu I:%3lu F:%3lu.%1lu L:%3lu",
        (unsigned long)g_prof_mahony_us,
        (unsigned long)g_prof_mahony_max_us,
        (unsigned long)g_prof_mahony_min_us,
        (unsigned long)g_prof_i2c_isr_us,
        (unsigned long)(g_prof_frame_rate_hz10 / 10),
        (unsigned long)(g_prof_frame_rate_hz10 % 10),
        (unsigned long)cpu_load_permil);

    return buf;
}
