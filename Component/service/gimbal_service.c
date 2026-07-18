/**
 * @file    gimbal_service.c
 * @brief   云台追踪 service 层实现: 适配 FreeRTOS + 读取驱动 + 调算法 + 下发。
 *
 * @details 对称 yaw_loop_service.c。纯算法在 gimbal_control.c, 本模块只做
 *          数据搬运 (摄像头目标 + IMU 姿态 → 算法 → 电机指令) 与状态发布。
 */
#include "service/gimbal_service.h"
#include "service/attitude_service.h"
#include "control/gimbal_control.h"
#include "UART/uart3.h"
#include "f32c/f32c.h"
#include "task/app_tasks.h"
#include "FreeRTOS.h"
#include "queue.h"

/** 目标丢失阈值: 帧龄超过此值视为目标丢失, 复位视觉 PI。
 *  MaixCam ~30Hz (33ms/帧), 取 150ms ≈ 5 帧未更新判丢失, 容忍偶尔丢帧。 */
#define GIMBAL_TARGET_LOST_TIMEOUT_MS  150

static QueueHandle_t s_state_queue = NULL;
static gimbal_control_t g_control;

bool gimbal_service_init(void)
{
    if (s_state_queue == NULL) {
        s_state_queue = xQueueCreate(1, sizeof(gimbal_status_t));
    }
    if (s_state_queue == NULL) {
        return false;
    }

    gimbal_control_init(&g_control);

    gimbal_status_t init = {0};
    (void)xQueueOverwrite(s_state_queue, &init);
    return true;
}

void gimbal_service_step_10ms(void)
{
    /* ── 读取摄像头目标 + 帧龄 ── */
    uint16_t tx = 0, ty = 0;
    uint32_t age_ms = 0;
    bool has_target = uart3_get_target(&tx, &ty, &age_ms);
    bool target_valid = has_target && (age_ms <= GIMBAL_TARGET_LOST_TIMEOUT_MS);

    /* ── 读取 IMU 姿态 + yaw 角速度 ── */
    app_attitude_t att;
    bool attitude_valid = attitude_service_get(&att) && att.valid;
    int16_t yaw_rate_dps = attitude_valid ? att.yaw_rate_dps : 0;

    /* ── 纯算法计算 ── */
    gimbal_output_t out;
    gimbal_control_update(&g_control, target_valid, tx, ty,
                          attitude_valid, yaw_rate_dps, &out);

    /* ── 下发两台电机速度 (f32c 内部保证帧间 >=1ms) ── */
    f32c_set_speed_rpm(F32C_PAN_ID, out.pan_rpm);
    f32c_set_speed_rpm(F32C_TILT_ID, out.tilt_rpm);

    /* ── 发布状态快照 ── */
    gimbal_status_t st;
    st.pan_rpm = out.pan_rpm;
    st.tilt_rpm = out.tilt_rpm;
    st.pan_visual_rpm = out.pan_visual_rpm;
    st.tilt_visual_rpm = out.tilt_visual_rpm;
    st.pan_ff_rpm = out.pan_ff_rpm;
    st.target_x = (uint16_t)out.target_x;
    st.target_y = (uint16_t)out.target_y;
    st.target_valid = out.target_valid;
    st.attitude_valid = out.attitude_valid;
    (void)xQueueOverwrite(s_state_queue, &st);
}

bool gimbal_service_get_status(gimbal_status_t *out)
{
    if (out == NULL || s_state_queue == NULL) {
        return false;
    }
    return (xQueuePeek(s_state_queue, out, 0) == pdPASS);
}
