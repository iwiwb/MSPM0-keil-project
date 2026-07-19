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

typedef struct {
    int32_t target_counts;
    int32_t travelled_counts;
    int32_t remaining_counts;
    int32_t line_position;
    int32_t steering_error;
    int32_t base_rpm;
    int32_t turn_rpm;
    int32_t left_target_rpm;
    int32_t right_target_rpm;
    uint32_t line_strength;
    uint8_t digital_mask;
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
bool line_tracking_service_start(int32_t target_counts,
                                 int32_t brake_margin);
bool line_tracking_service_abort(void);

/** 10ms 上层入口：先采集灰度并更新循迹目标，再由调用者通知速度环。 */
void line_tracking_service_step_10ms(void);

bool line_tracking_service_get_state(line_tracking_service_state_t *out);
bool line_tracking_service_is_active_snapshot(void);

#endif /* LINE_TRACKING_SERVICE_H */
