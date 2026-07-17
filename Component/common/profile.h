/**
 * @file    profile.h
 * @brief   运行时性能探针：SysTick 精确计时 + 可 GDB 读取的全局变量。
 *
 * @details 在 Cortex-M0+（无 DWT 周期计数器）上用 SysTick 做 µs 级计时。
 *          所有测量结果写入 volatile 全局变量，可通过以下方式读取：
 *          - UART / OLED（代码内打印）
 *          - OpenOCD `mdw` 命令（运行中读 SRAM）
 *          - GDB `p` 命令（断点处查看）
 *
 * @note    SysTick 在 FreeRTOS 下以 1kHz 重载运行 (LOAD=79999, 80MHz/1000-1)。
 *          VAL 向下计数，每 80 个 cycle = 1µs。
 *
 * 使用示例:
 * @code
 *   #include "common/profile.h"
 *
 *   void my_func(void) {
 *       PROFILE_START();
 *       // ... 被测代码 ...
 *       PROFILE_END(&g_profile_my_func_us);
 *   }
 * @endcode
 */
#ifndef PROFILE_H
#define PROFILE_H

#include <stdint.h>
#include <stdbool.h>
#include "ti_msp_dl_config.h"   /* CPUCLK_FREQ, SysTick->LOAD */

#ifdef __cplusplus
extern "C" {
#endif

/* ═══════════════════════════════════════════════════════════════════════
 *  计时精度常量
 * ═══════════════════════════════════════════════════════════════════════ */

/** SysTick 重载值 + 1（完整计数周期）。FreeRTOS 设 LOAD=79999。 */
#define PROFILE_SYSTICK_PERIOD  (SysTick->LOAD + 1U)

/** 每微秒对应的 CPU cycles 数。80MHz → 80 cycles/µs。 */
#define PROFILE_CYCLES_PER_US   (CPUCLK_FREQ / 1000000U)


/* ═══════════════════════════════════════════════════════════════════════
 *  全局探针变量（volatile，确保 GDB/OpenOCD 可实时读取）
 * ═══════════════════════════════════════════════════════════════════════ */

/** Mahony 解算耗时 (µs)，每帧更新。 */
extern volatile uint32_t g_prof_mahony_us;

/** Mahony 解算历史最大耗时 (µs)。 */
extern volatile uint32_t g_prof_mahony_max_us;

/** Mahony 解算历史最小耗时 (µs)，初始化为 UINT32_MAX。 */
extern volatile uint32_t g_prof_mahony_min_us;

/** I2C ISR (i2c0_irq_handler) 总耗时 (µs)，每帧更新。 */
extern volatile uint32_t g_prof_i2c_isr_us;

/** I2C ISR 历史最大耗时 (µs)。 */
extern volatile uint32_t g_prof_i2c_isr_max_us;

/** 姿态任务每帧总存活时间 (µs)，从 async_start 到下一帧 async_start。 */
extern volatile uint32_t g_prof_frame_total_us;

/** 姿态任务帧率 (Hz×10)，保留一位小数。 */
extern volatile uint32_t g_prof_frame_rate_hz10;

/** 探头已初始化标志（防止 SysTick LOAD 为 0 时使用）。 */
extern volatile bool g_prof_ready;

/* ── Mahony 分段耗时 (µs)，精确定位瓶颈 ── */
extern volatile uint32_t g_prof_sect_dtconv;    /* dt + 单位换算 */
extern volatile uint32_t g_prof_sect_zru;       /* ZRU 静止检测 (含 sqrtf) */
extern volatile uint32_t g_prof_sect_accel;     /* 加速度归一化 (sqrtf) */
extern volatile uint32_t g_prof_sect_gravity;   /* 重力叉积 + PI 补偿 */
extern volatile uint32_t g_prof_sect_quat;      /* 四元数微分+积分+归一化 */
extern volatile uint32_t g_prof_sect_euler;     /* 四元数→欧拉角 (atan2f×3+asinf) */


/* ═══════════════════════════════════════════════════════════════════════
 *  探针宏
 *
 *  PROFILE_ENTER / PROFILE_EXIT 成对使用，计算之间的 µs 数。
 *  实现原理：读 SysTick->VAL 起始值与结束值，差值 / 80 = µs。
 *  正确处理 SysTick 向下计数和 reload 边界。
 * ═══════════════════════════════════════════════════════════════════════ */

/**
 * @brief 在函数/代码块开头放置，声明局部变量并记录起始 VAL。
 * @note  必须在同一作用域内与 PROFILE_END 配对。
 */
#define PROFILE_START()                                                    \
    uint32_t _prof_start_val;                                              \
    uint32_t _prof_end_val;                                                \
    uint32_t _prof_elapsed;                                                \
    _prof_start_val = SysTick->VAL

/**
 * @brief 分段快照：记录从 start_val 到当前的耗时 (µs) 到 store_us。
 * @param store_us  目标变量
 * @param start_val 之前记录的 SysTick->VAL 起始值
 */
#define PROFILE_SNAP(store_us, start_val)                                  \
    do {                                                                   \
        uint32_t _snap_end = SysTick->VAL;                                 \
        uint32_t _snap_elapsed;                                            \
        if ((start_val) >= _snap_end) {                                    \
            _snap_elapsed = (start_val) - _snap_end;                       \
        } else {                                                           \
            _snap_elapsed = (start_val) +                                  \
                (PROFILE_SYSTICK_PERIOD - _snap_end);                      \
        }                                                                  \
        (store_us) = _snap_elapsed / PROFILE_CYCLES_PER_US;                \
    } while(0)

/**
 * @brief 在函数/代码块结尾放置，计算耗时并存入目标变量。
 * @param store_us  volatile uint32_t* 或 uint32_t*，用于存储耗时 (µs)
 */
#define PROFILE_END(store_us)                                              \
    do {                                                                   \
        _prof_end_val = SysTick->VAL;                                      \
        /* SysTick 向下计数：start >= end 正常，start < end 说明 reload */ \
        if (_prof_start_val >= _prof_end_val) {                            \
            _prof_elapsed = _prof_start_val - _prof_end_val;               \
        } else {                                                           \
            _prof_elapsed = _prof_start_val +                              \
                            (PROFILE_SYSTICK_PERIOD - _prof_end_val);      \
        }                                                                  \
        (store_us) = _prof_elapsed / PROFILE_CYCLES_PER_US;                \
    } while(0)


/* ═══════════════════════════════════════════════════════════════════════
 *  API
 * ═══════════════════════════════════════════════════════════════════════ */

/**
 * @brief  初始化探针变量（在系统就绪后调用一次）。
 * @note   会读 SysTick->LOAD 验证 FreeRTOS 已启动（LOAD 非零）。
 */
void profile_init(void);

/**
 * @brief  更新滚动最大值/最小值。
 * @note   由探针宏在测量后自动调用。
 */
void profile_update_mahony(uint32_t elapsed_us);
void profile_update_isr(uint32_t elapsed_us);

/**
 * @brief  获取格式化的性能摘要字符串（用于 OLED/UART 打印）。
 * @param  buf  输出缓冲区，至少 128 字节
 * @param  size 缓冲区大小
 * @return buf 指针
 */
char *profile_get_summary(char *buf, size_t size);

#ifdef __cplusplus
}
#endif

#endif /* PROFILE_H */
