/**
 * @file    buzzer.h
 * @brief   蜂鸣器控制接口
 * @note    蜂鸣器引脚: PA7 (高电平鸣叫)
 *          GPIO 初始状态已由 SYSCFG_DL_init() 配置
 */
#ifndef BUZZER_H
#define BUZZER_H

#include <stdint.h>

/** @brief 初始化蜂鸣器 (GPIO 已由 SysConfig 配置) */
void buzzer_init(void);

/** @brief 触发一声鸣叫 (100ms 后自动关闭，非阻塞) */
void buzzer_beep(void);

/** @brief 每 10ms 调用一次，管理关断计时 */
void buzzer_tick(void);

#endif /* BUZZER_H */
