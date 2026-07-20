/**
 * @file line_tracking_service.h
 * @brief 循线外环service：发布基础速度、差速修正和安全状态。
 */
#ifndef LINE_TRACKING_SERVICE_H
#define LINE_TRACKING_SERVICE_H

#include <stdbool.h>
#include <stdint.h>
#include "gray_sensor/gray_sensor.h"

typedef enum {
    LINE_TRACK_FAULT_NONE = 0,
    LINE_TRACK_FAULT_ADC,
    LINE_TRACK_FAULT_CALIBRATION,
    LINE_TRACK_FAULT_LOST,
    LINE_TRACK_FAULT_SPEED_STATE,
    LINE_TRACK_FAULT_PROGRESS
} line_tracking_fault_t;

/** 供app_tasks胶水层和UI只读的循线状态快照。 */
typedef struct {
    int32_t target_counts;
    int32_t travelled_counts;
    int32_t remaining_counts;
    int32_t line_position;
    int32_t steering_error;
    int32_t base_rpm;       /* 启动命令给定的基础速度 */
    int32_t turn_rpm;       /* 循迹外环输出的差速修正 */
    uint32_t line_strength;
    uint8_t digital_mask;
    bool output_valid;      /* true=本周期base/turn可供胶水层合成 */
    bool active;
    bool reached;
    bool aborted;
    bool sensor_valid;
    bool line_detected;
    line_tracking_fault_t fault;
    uint16_t raw[GRAY_SENSOR_CHANNEL_COUNT];
    uint16_t normalized[GRAY_SENSOR_CHANNEL_COUNT];
} line_tracking_service_state_t;

bool line_tracking_service_init(void);

/** 启动定距循迹：仅接收目标编码器计数和基础轮速。 */
bool line_tracking_service_start(int32_t target_counts,
                                 int32_t base_rpm);
bool line_tracking_service_abort(void);

/** 10ms外环入口：采集灰度并发布base/turn，调用者负责合成轮速。 */
void line_tracking_service_step_10ms(void);

bool line_tracking_service_get_state(line_tracking_service_state_t *out);
bool line_tracking_service_is_active_snapshot(void);

#endif /* LINE_TRACKING_SERVICE_H */
