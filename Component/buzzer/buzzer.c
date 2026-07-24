/**
 * @file    buzzer.c
 * @brief   蜂鸣器控制模块 (PA7, 高电平鸣叫)
 * @note    蜂鸣器引脚: PA7 (已在 SysConfig GPIO_BUZZER 中配置)
 *          鸣叫极性: 高电平鸣叫 (set 鸣叫, clear 关闭)
 *          每 10ms 调用 buzzer_tick() 管理关断计时
 *          GPIO 初始状态已由 SYSCFG_DL_init() 配置
 */
#include "buzzer.h"
#include "ti_msp_dl_config.h"

#define BUZZER_BEEP_DURATION_TICKS 10  /**< 鸣叫持续 10 个 10ms = 100ms */

static uint8_t g_beep_ticks = 0;  /**< 剩余鸣叫 10ms 周期数 */

/**
 * @brief  蜂鸣器初始化
 * @note   GPIO 已在 SYSCFG_DL_init() 中初始化，此处确保初始为关闭状态
 */
void buzzer_init(void)
{
    DL_GPIO_clearPins(GPIO_BUZZER_PORT, GPIO_BUZZER_PIN_7_PIN);
    g_beep_ticks = 0;
}

/**
 * @brief  触发一声鸣叫
 * @note   非阻塞：仅拉高 PA7 并设定 100ms 关断计时
 *         重复调用会刷新计时
 */
void buzzer_beep(void)
{
    DL_GPIO_setPins(GPIO_BUZZER_PORT, GPIO_BUZZER_PIN_7_PIN);
    g_beep_ticks = BUZZER_BEEP_DURATION_TICKS;
}

/**
 * @brief  每 10ms 调用一次，管理关断计时
 * @note   若计时归零则拉低 PA7 关闭蜂鸣器
 */
void buzzer_tick(void)
{
    if (g_beep_ticks > 0) {
        g_beep_ticks--;
        if (g_beep_ticks == 0) {
            DL_GPIO_clearPins(GPIO_BUZZER_PORT, GPIO_BUZZER_PIN_7_PIN);
        }
    }
}
