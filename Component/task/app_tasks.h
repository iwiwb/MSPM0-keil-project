/**
 * @file    app_tasks.h
 * @brief   speed-only 应用层 FreeRTOS 任务与对外控制/状态接口
 */
#ifndef APP_TASKS_H
#define APP_TASKS_H

#include <stdbool.h>
#include <stdint.h>

/** @brief 对外两轮速度快照；不包含 PWM/PID 等内部状态。 */
typedef struct {
    int32_t left_rpm;
    int32_t right_rpm;
    int32_t left_target_rpm;
    int32_t right_target_rpm;
    bool stopped;
} app_wheel_speed_t;


bool app_tasks_set_wheel_speed_target(int32_t left_rpm, int32_t right_rpm);
bool app_tasks_get_wheel_speed(app_wheel_speed_t *out);

void app_tasks_start(void);

#endif /* APP_TASKS_H */
