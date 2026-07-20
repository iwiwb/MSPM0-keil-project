#ifndef APP_TASKS_H
#define APP_TASKS_H

#include <stdbool.h>
#include <stdint.h>
#include "service/line_tracking_service.h"

typedef struct {
    int32_t left_rpm;
    int32_t right_rpm;
    int32_t left_target_rpm;
    int32_t right_target_rpm;
    bool stopped;
} app_wheel_speed_t;

typedef struct {
    int32_t target_counts;
    int32_t travelled_counts;
    int32_t remaining_counts;
    int32_t cruise_rpm;
    bool active;
    bool reached;
    bool fault;
} app_distance_status_t;

typedef struct {
    line_tracking_service_state_t control;
    int32_t selected_distance_counts;
    uint8_t selected_distance_index;
    uint32_t control_overruns;
} app_line_tracking_status_t;

bool app_tasks_set_wheel_speed_target(int32_t left_rpm, int32_t right_rpm);
bool app_tasks_get_wheel_speed(app_wheel_speed_t *out);

bool app_tasks_drive_distance(int32_t target_counts, int32_t cruise_rpm,
                              int32_t brake_margin);
bool app_tasks_abort_distance(void);
bool app_tasks_get_distance_status(app_distance_status_t *out);

/**
 * @brief 从任务上下文启动定距循线。
 * @param target_counts 本次行驶的编码器目标计数，必须大于0。
 * @param base_rpm      两轮公共基础速度，循线外环只在此基础上叠加差速。
 */
bool app_tasks_start_line_tracking(int32_t target_counts,
                                   int32_t base_rpm);
bool app_tasks_abort_line_tracking(void);
bool app_tasks_get_line_tracking_status(app_line_tracking_status_t *out);

void app_tasks_start(void);

#endif /* APP_TASKS_H */
