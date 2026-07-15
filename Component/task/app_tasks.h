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

/** @brief 距离控制状态快照。 */
typedef struct {
    int32_t target_counts;     /**< 目标脉冲数 */
    int32_t travelled_counts;  /**< 已行驶脉冲 */
    int32_t remaining_counts;  /**< 剩余脉冲 */
    int32_t cruise_rpm;        /**< 巡航速度 RPM */
    bool active;               /**< true=正在行驶 */
    bool reached;              /**< true=已到达并制动 */
} app_distance_status_t;


bool app_tasks_set_wheel_speed_target(int32_t left_rpm, int32_t right_rpm);
bool app_tasks_get_wheel_speed(app_wheel_speed_t *out);

/* ── 距离控制 ──
 * 单位：编码器脉冲数（13200 脉冲 = 输出轴 1 圈）。
 * 运动形态：直行（左右轮同速同向），统计左右轮平均累计计数。
 * 停车策略：匀速行驶，到 target - brake_margin 时下发 (0,0) 由速度环制动。 */

/** 启动一次距离行驶。cruise_rpm 带符号（正=前进，负=后退）。
 *  行驶期间外部速度目标 API 将被拒绝。返回 true=命令已入队。 */
bool app_tasks_drive_distance(int32_t target_counts, int32_t cruise_rpm);

/** 紧急中止当前距离行驶并制动。 */
bool app_tasks_abort_distance(void);

/** 只读取出距离控制状态。 */
bool app_tasks_get_distance_status(app_distance_status_t *out);

void app_tasks_start(void);

#endif /* APP_TASKS_H */
