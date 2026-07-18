/**
 * @file    gimbal_service.h
 * @brief   云台追踪 service：RTOS/驱动适配与俯仰安全状态机
 */
#ifndef GIMBAL_SERVICE_H
#define GIMBAL_SERVICE_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    GIMBAL_TILT_STATE_DISABLED = 0,
    GIMBAL_TILT_STATE_STARTING,
    GIMBAL_TILT_STATE_ACTIVE,
    GIMBAL_TILT_STATE_FAULT
} gimbal_tilt_state_t;

typedef enum {
    GIMBAL_TILT_FAULT_NONE = 0,
    GIMBAL_TILT_FAULT_UART_INIT,
    GIMBAL_TILT_FAULT_COMM,
    GIMBAL_TILT_FAULT_FEEDBACK_VALUE,
    GIMBAL_TILT_FAULT_START_FORBIDDEN,
    GIMBAL_TILT_FAULT_START_UNSTABLE,
    GIMBAL_TILT_FAULT_ANGLE_LIMIT,
    GIMBAL_TILT_FAULT_MAPPING,
    GIMBAL_TILT_FAULT_FEEDBACK_STALE,
    GIMBAL_TILT_FAULT_CONTROL_OVERRUN
} gimbal_tilt_fault_t;

typedef struct {
    int16_t pan_rpm;
    int16_t tilt_rpm;             /**< 视觉外环要求的俯仰目标速度，不直接下发 */
    int16_t pan_visual_rpm;
    int16_t tilt_visual_rpm;
    int16_t pan_ff_rpm;
    uint16_t target_x;
    uint16_t target_y;
    bool target_valid;
    bool attitude_valid;

    int32_t tilt_target_deg10;
    int32_t tilt_total_deg10;
    int32_t tilt_safe_min_deg10;
    int32_t tilt_safe_max_deg10;
    uint16_t tilt_mechanical_deg10;
    uint16_t tilt_mech_age_ms;
    uint16_t tilt_total_age_ms;
    gimbal_tilt_state_t tilt_state;
    gimbal_tilt_fault_t tilt_fault;
    bool tilt_enabled;
    bool tilt_limit_low;
    bool tilt_limit_high;
} gimbal_status_t;

bool gimbal_service_init(void);

/** 调度器启动后执行电机安全握手。ID2 未通过反馈校验时绝不使能。 */
bool gimbal_service_motor_start(void);

/** 10ms 控制入口。period_count>1 表示错过周期，ID2 锁存故障。 */
void gimbal_service_step_10ms(uint32_t period_count);

/** 任务检测到执行间隔/耗时超限时锁存 ID2 时序故障。 */
void gimbal_service_control_overrun(void);

bool gimbal_service_get_status(gimbal_status_t *out);

#endif /* GIMBAL_SERVICE_H */
