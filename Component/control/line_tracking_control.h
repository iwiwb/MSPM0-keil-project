/**
 * @file line_tracking_control.h
 * @brief 循线纯算法接口：输入灰度帧，输出差速修正turn_rpm。
 */
#ifndef LINE_TRACKING_CONTROL_H
#define LINE_TRACKING_CONTROL_H

#include <stdbool.h>
#include <stdint.h>
#include "gray_sensor/gray_sensor.h"
#include "pid/pid.h"

typedef struct {
    pid_pos_t steering_pid;
    int32_t last_position;
    int8_t search_direction;
    uint16_t lost_ticks;
    bool line_ever_detected;
} line_tracking_control_t;

/** 外环结果不含基础速度和左右轮目标，避免与速度内环耦合。 */
typedef struct {
    int32_t position;       /* 黑线加权位置，左负右正，范围约 ±7×1024 */
    int32_t steering_error; /* PID误差，等于 -position */
    int32_t turn_rpm;       /* 外环差速修正量，不包含基础速度 */
    uint32_t line_strength;
    bool sensor_valid;
    bool line_detected;
    bool stop_required;
} line_tracking_output_t;

void line_tracking_control_init(line_tracking_control_t *ctx);
void line_tracking_control_reset(line_tracking_control_t *ctx);
void line_tracking_control_update(line_tracking_control_t *ctx,
                                  const gray_sensor_data_t *sensor,
                                  line_tracking_output_t *out);

#endif /* LINE_TRACKING_CONTROL_H */
