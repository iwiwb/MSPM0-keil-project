/**
 * @file    gimbal_service.c
 * @brief   云台追踪 service 与俯仰位置安全状态机
 *
 * @details ID1 偏航保持速度模式。ID2 俯仰使用多圈位置直通模式；只有在
 *          两轮机械角/总角反馈稳定且处于 330°→0°→220° 安全圆弧时使能。
 *          任一反馈、映射、时序或通信故障都会锁存并反复发送 ID2 失能，
 *          不自动恢复；ID1 偏航控制继续运行。
 */
#include "service/gimbal_service.h"
#include "service/attitude_service.h"
#include "control/gimbal_control.h"
#include "control/gimbal_tilt_limit.h"
#include "UART/uart2.h"
#include "UART/uart3.h"
#include "f32c/f32c.h"
#include "task/app_tasks.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include <string.h>

#define GIMBAL_TARGET_LOST_TIMEOUT_MS   150U
#define F32C_FEEDBACK_TIMEOUT_MS        4U
#define TILT_FEEDBACK_MAX_AGE_MS        30U
#define TILT_START_STABLE_TOL_DEG10     5U
#define TILT_MAPPING_TOL_DEG10          50U
#define TILT_START_DISABLE_REPEATS      3U

typedef struct {
    gimbal_tilt_state_t state;
    gimbal_tilt_fault_t fault;
    gimbal_tilt_limit_t limit;
    uint16_t mechanical_deg10;
    int32_t total_deg10;
    TickType_t mechanical_tick;
    TickType_t total_tick;
    int32_t target_deg10;
    bool enabled;
    bool request_mechanical_next;
    bool limit_low;
    bool limit_high;
    uint8_t hold_cycles;
} tilt_runtime_t;

static QueueHandle_t s_state_queue = NULL;
static gimbal_control_t s_control;
static gimbal_output_t s_last_output;
static tilt_runtime_t s_tilt;

static uint32_t tick_age_ms(TickType_t sample_tick)
{
    if (sample_tick == 0U) return UINT32_MAX;
    return (uint32_t)(xTaskGetTickCount() - sample_tick) * portTICK_PERIOD_MS;
}

static void publish_status(void)
{
    if (s_state_queue == NULL) return;

    gimbal_status_t st;
    memset(&st, 0, sizeof(st));
    st.pan_rpm = s_last_output.pan_rpm;
    st.tilt_rpm = s_last_output.tilt_rpm;
    st.pan_visual_rpm = s_last_output.pan_visual_rpm;
    st.tilt_visual_rpm = s_last_output.tilt_visual_rpm;
    st.pan_ff_rpm = s_last_output.pan_ff_rpm;
    st.target_x = (uint16_t)s_last_output.target_x;
    st.target_y = (uint16_t)s_last_output.target_y;
    st.target_valid = s_last_output.target_valid;
    st.attitude_valid = s_last_output.attitude_valid;

    st.tilt_target_deg10 = s_tilt.target_deg10;
    st.tilt_total_deg10 = s_tilt.total_deg10;
    st.tilt_mechanical_deg10 = s_tilt.mechanical_deg10;
    st.tilt_safe_min_deg10 = s_tilt.limit.safe_min_total_deg10;
    st.tilt_safe_max_deg10 = s_tilt.limit.safe_max_total_deg10;
    uint32_t mech_age = tick_age_ms(s_tilt.mechanical_tick);
    uint32_t total_age = tick_age_ms(s_tilt.total_tick);
    st.tilt_mech_age_ms = mech_age > UINT16_MAX ? UINT16_MAX : (uint16_t)mech_age;
    st.tilt_total_age_ms = total_age > UINT16_MAX ? UINT16_MAX : (uint16_t)total_age;
    st.tilt_state = s_tilt.state;
    st.tilt_fault = s_tilt.fault;
    st.tilt_enabled = s_tilt.enabled;
    st.tilt_limit_low = s_tilt.limit_low;
    st.tilt_limit_high = s_tilt.limit_high;
    (void)xQueueOverwrite(s_state_queue, &st);
}

static void latch_tilt_fault(gimbal_tilt_fault_t fault)
{
    if (s_tilt.state != GIMBAL_TILT_STATE_FAULT) {
        s_tilt.state = GIMBAL_TILT_STATE_FAULT;
        s_tilt.fault = fault;
        s_tilt.enabled = false;
        gimbal_control_reset_tilt(&s_control);
    }
    /* 失能帧允许重复；即使首次 TX 失败，后续周期仍会重试。 */
    (void)f32c_disable(F32C_TILT_ID);
}

static bool request_feedback(uint8_t type, int32_t *value)
{
    if (!f32c_request_feedback(F32C_TILT_ID, type, value,
                               F32C_FEEDBACK_TIMEOUT_MS)) {
        latch_tilt_fault(GIMBAL_TILT_FAULT_COMM);
        return false;
    }
    return true;
}

static bool read_feedback_pair(uint16_t *mechanical, int32_t *total)
{
    int32_t raw_mechanical;
    if (!request_feedback(F32C_FEEDBACK_MECHANICAL, &raw_mechanical)) {
        return false;
    }
    if (raw_mechanical < 0 || raw_mechanical >= 3600) {
        latch_tilt_fault(GIMBAL_TILT_FAULT_FEEDBACK_VALUE);
        return false;
    }

    if (!request_feedback(F32C_FEEDBACK_TOTAL, total)) {
        return false;
    }
    *mechanical = (uint16_t)raw_mechanical;
    return true;
}

static bool total_difference_stable(int32_t a, int32_t b)
{
    int64_t diff = (int64_t)a - b;
    if (diff < 0) diff = -diff;
    return diff <= TILT_START_STABLE_TOL_DEG10;
}

bool gimbal_service_init(void)
{
    if (s_state_queue == NULL) {
        s_state_queue = xQueueCreate(1, sizeof(gimbal_status_t));
    }
    if (s_state_queue == NULL) return false;

    gimbal_control_init(&s_control);
    memset(&s_last_output, 0, sizeof(s_last_output));
    memset(&s_tilt, 0, sizeof(s_tilt));
    s_tilt.state = GIMBAL_TILT_STATE_DISABLED;
    publish_status();
    return true;
}

bool gimbal_service_motor_start(void)
{
    s_tilt.state = GIMBAL_TILT_STATE_STARTING;
    s_tilt.fault = GIMBAL_TILT_FAULT_NONE;
    s_tilt.enabled = false;
    publish_status();

    if (!uart2_start_rx()) {
        latch_tilt_fault(GIMBAL_TILT_FAULT_UART_INIT);
        publish_status();
        return false;
    }

    /* 对共享总线的最初命令连续三次失能 ID2。协议没有 ACK，重复完整帧并
     * 等待稳定反馈是纯软件可做到的最保守确认；真正硬保证仍需硬件使能门。 */
    for (uint32_t i = 0U; i < TILT_START_DISABLE_REPEATS; i++) {
        if (!f32c_disable(F32C_TILT_ID)) {
            latch_tilt_fault(GIMBAL_TILT_FAULT_COMM);
            publish_status();
            return false;
        }
    }
    vTaskDelay(pdMS_TO_TICKS(5));

    /* ID1 独立保持速度模式：先装入零速，再使能。 */
    if (!f32c_set_mode(F32C_PAN_ID, F32C_MODE_SPEED) ||
        !f32c_set_speed_rpm(F32C_PAN_ID, 0) ||
        !f32c_enable(F32C_PAN_ID)) {
        latch_tilt_fault(GIMBAL_TILT_FAULT_COMM);
        publish_status();
        return false;
    }

    uint16_t mech1, mech2, mech3;
    int32_t total1, total2, total3;
    if (!read_feedback_pair(&mech1, &total1) ||
        !read_feedback_pair(&mech2, &total2)) {
        publish_status();
        return false;
    }
    if (!gimbal_tilt_mechanical_is_safe(mech1) ||
        !gimbal_tilt_mechanical_is_safe(mech2)) {
        latch_tilt_fault(GIMBAL_TILT_FAULT_START_FORBIDDEN);
        publish_status();
        return false;
    }
    if (gimbal_tilt_circular_diff_deg10(mech1, mech2) >
            TILT_START_STABLE_TOL_DEG10 ||
        !total_difference_stable(total1, total2)) {
        latch_tilt_fault(GIMBAL_TILT_FAULT_START_UNSTABLE);
        publish_status();
        return false;
    }

    if (!f32c_set_mode(F32C_TILT_ID, F32C_MODE_MULTI) ||
        !f32c_set_speed_rpm(F32C_TILT_ID,
                            GIMBAL_TILT_POSITION_MAX_RPM) ||
        !read_feedback_pair(&mech3, &total3)) {
        if (s_tilt.state != GIMBAL_TILT_STATE_FAULT)
            latch_tilt_fault(GIMBAL_TILT_FAULT_COMM);
        publish_status();
        return false;
    }
    if (!gimbal_tilt_mechanical_is_safe(mech3) ||
        gimbal_tilt_circular_diff_deg10(mech2, mech3) >
            TILT_START_STABLE_TOL_DEG10 ||
        !total_difference_stable(total2, total3)) {
        latch_tilt_fault(GIMBAL_TILT_FAULT_START_UNSTABLE);
        publish_status();
        return false;
    }

    if (!gimbal_tilt_limit_init(&s_tilt.limit, mech3, total3)) {
        latch_tilt_fault(GIMBAL_TILT_FAULT_START_FORBIDDEN);
        publish_status();
        return false;
    }

    s_tilt.mechanical_deg10 = mech3;
    s_tilt.total_deg10 = total3;
    s_tilt.mechanical_tick = xTaskGetTickCount();
    s_tilt.total_tick = s_tilt.mechanical_tick;
    s_tilt.target_deg10 = total3;

    /* 先预装当前位置目标，最后才允许 ID2 上使能。 */
    if (!f32c_set_multi_position_deg10(F32C_TILT_ID, total3) ||
        !f32c_enable(F32C_TILT_ID)) {
        latch_tilt_fault(GIMBAL_TILT_FAULT_COMM);
        publish_status();
        return false;
    }

    s_tilt.state = GIMBAL_TILT_STATE_ACTIVE;
    s_tilt.enabled = true;
    s_tilt.request_mechanical_next = true;
    s_tilt.hold_cycles = 1U;
    publish_status();
    return true;
}

static bool active_feedback_step(void)
{
    int32_t value;
    if (s_tilt.request_mechanical_next) {
        if (!request_feedback(F32C_FEEDBACK_MECHANICAL, &value)) return false;
        if (value < 0 || value >= 3600) {
            latch_tilt_fault(GIMBAL_TILT_FAULT_FEEDBACK_VALUE);
            return false;
        }
        s_tilt.mechanical_deg10 = (uint16_t)value;
        s_tilt.mechanical_tick = xTaskGetTickCount();
        if (!gimbal_tilt_mechanical_is_safe(s_tilt.mechanical_deg10)) {
            latch_tilt_fault(GIMBAL_TILT_FAULT_ANGLE_LIMIT);
            return false;
        }
    } else {
        if (!request_feedback(F32C_FEEDBACK_TOTAL, &value)) return false;
        s_tilt.total_deg10 = value;
        s_tilt.total_tick = xTaskGetTickCount();
        if (!gimbal_tilt_total_is_safe(&s_tilt.limit, s_tilt.total_deg10)) {
            latch_tilt_fault(GIMBAL_TILT_FAULT_ANGLE_LIMIT);
            return false;
        }
    }
    s_tilt.request_mechanical_next = !s_tilt.request_mechanical_next;

    if (tick_age_ms(s_tilt.mechanical_tick) > TILT_FEEDBACK_MAX_AGE_MS ||
        tick_age_ms(s_tilt.total_tick) > TILT_FEEDBACK_MAX_AGE_MS) {
        latch_tilt_fault(GIMBAL_TILT_FAULT_FEEDBACK_STALE);
        return false;
    }
    if (!gimbal_tilt_mapping_is_consistent(&s_tilt.limit,
                                            s_tilt.mechanical_deg10,
                                            s_tilt.total_deg10,
                                            TILT_MAPPING_TOL_DEG10)) {
        latch_tilt_fault(GIMBAL_TILT_FAULT_MAPPING);
        return false;
    }
    return true;
}

void gimbal_service_step_10ms(uint32_t period_count)
{
    if (period_count > 1U && s_tilt.state == GIMBAL_TILT_STATE_ACTIVE) {
        latch_tilt_fault(GIMBAL_TILT_FAULT_CONTROL_OVERRUN);
    }

    uint16_t tx = 0U, ty = 0U;
    uint32_t age_ms = 0U;
    bool has_target = uart3_get_target(&tx, &ty, &age_ms);
    bool target_valid = has_target && age_ms <= GIMBAL_TARGET_LOST_TIMEOUT_MS;

    app_attitude_t att;
    bool attitude_valid = attitude_service_get(&att) && att.valid;
    int16_t yaw_rate_dps = attitude_valid ? att.yaw_rate_dps : 0;

    if (s_tilt.state != GIMBAL_TILT_STATE_ACTIVE) {
        gimbal_control_reset_tilt(&s_control);
    }
    gimbal_control_update(&s_control, target_valid, tx, ty,
                          attitude_valid, yaw_rate_dps, &s_last_output);

    /* ID1 始终维持原速度控制；ID2 故障不主动停止偏航。 */
    if (!f32c_set_speed_rpm(F32C_PAN_ID, s_last_output.pan_rpm) &&
        s_tilt.state == GIMBAL_TILT_STATE_ACTIVE) {
        latch_tilt_fault(GIMBAL_TILT_FAULT_COMM);
    }

    if (s_tilt.state == GIMBAL_TILT_STATE_ACTIVE) {
        if (!active_feedback_step()) {
            publish_status();
            return;
        }

        int16_t requested_rpm = s_tilt.hold_cycles > 0U
                              ? 0 : s_last_output.tilt_rpm;
        if (s_tilt.hold_cycles > 0U) s_tilt.hold_cycles--;
        s_tilt.target_deg10 = gimbal_tilt_limit_update(
            &s_tilt.limit, requested_rpm,
            &s_tilt.limit_low, &s_tilt.limit_high);
        if (s_tilt.limit_low || s_tilt.limit_high) {
            gimbal_control_reset_tilt(&s_control);
        }

        if (!f32c_set_multi_position_deg10(F32C_TILT_ID,
                                            s_tilt.target_deg10)) {
            latch_tilt_fault(GIMBAL_TILT_FAULT_COMM);
        }
    } else if (s_tilt.state == GIMBAL_TILT_STATE_FAULT) {
        /* 首次失能可能因通信故障失败；每个周期优先重发，不能等待100ms。 */
        (void)f32c_disable(F32C_TILT_ID);
    }

    publish_status();
}

void gimbal_service_control_overrun(void)
{
    if (s_tilt.state == GIMBAL_TILT_STATE_ACTIVE) {
        latch_tilt_fault(GIMBAL_TILT_FAULT_CONTROL_OVERRUN);
        publish_status();
    }
}

bool gimbal_service_get_status(gimbal_status_t *out)
{
    if (out == NULL || s_state_queue == NULL) return false;
    return xQueuePeek(s_state_queue, out, 0) == pdPASS;
}
