/**
 * @file    gimbal_control.c
 * @brief   云台视觉追踪 + IMU 前馈 纯算法实现
 *
 * @details 单位约定: 像素 (px), 角速度 (°/s), RPM; PID 系数 milli (×1000)。
 *          不依赖 FreeRTOS/硬件驱动, 由 gimbal_service 每 10ms 调用一次。
 */
#include "control/gimbal_control.h"
#include <stddef.h>   /* NULL */

/* ═══════════════════════════════════════════════════════════════════════════
 *  可调参数区 (实机调试在此修改)
 * ═══════════════════════════════════════════════════════════════════════════ */

/** 摄像头画面中心 (MaixCam 320×240) */
#define CAM_CX                  160
#define CAM_CY                  120

/** 电机转速限幅 (留余量便于前馈叠加不饱和; 手册上限 1000) */
#define PAN_MAX_RPM             600
#define TILT_MAX_RPM            600

/** 电机转向极性 ±1: 若目标在右却向左转, 改 PAN_DIR=-1; 俯仰同理。
 *  作用于最终电机指令 (视觉+前馈合成后统一翻转)。 */
#define PAN_DIR                 1
#define TILT_DIR                1

/** IMU 前馈增益 milli (×1000): pan_ff = -yaw_rate_dps × gain。
 *  1000 = 1 RPM/(°/s): 载体 10°/s 偏航 → 云台 10 RPM 反向补偿。
 *  实机从小到大调, 观察载体扰动时视场是否稳住。 */
#define PAN_FF_GAIN_MILLI       1000

/** 视觉 PI 增益 (位置式, 输入像素误差, 输出 RPM)。
 *  Kp=2.0 → 160px 误差 ≈ 320 RPM; Ki=0.2 消除稳态偏差; Kd=0。 */
#define PAN_KP_MILLI            2000
#define PAN_KI_MILLI            200
#define PAN_KD_MILLI            0
#define TILT_KP_MILLI           2000
#define TILT_KI_MILLI           200
#define TILT_KD_MILLI           0

/* ═══════════════════════════════════════════════════════════════════════════
 *  内部辅助
 * ═══════════════════════════════════════════════════════════════════════════ */

static int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi)
{
    if (v > hi) return hi;
    if (v < lo) return lo;
    return v;
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  公开接口
 * ═══════════════════════════════════════════════════════════════════════════ */

void gimbal_control_init(gimbal_control_t *c)
{
    if (c == NULL) return;
    /* PID 输出限幅 ±MAX, 合成时再统一 clamp */
    pid_pos_init(&c->pan_pid, PAN_KP_MILLI, PAN_KI_MILLI, PAN_KD_MILLI,
                 -PAN_MAX_RPM, PAN_MAX_RPM);
    pid_pos_init(&c->tilt_pid, TILT_KP_MILLI, TILT_KI_MILLI, TILT_KD_MILLI,
                 -TILT_MAX_RPM, TILT_MAX_RPM);
}

void gimbal_control_reset(gimbal_control_t *c)
{
    if (c == NULL) return;
    pid_pos_reset(&c->pan_pid);
    pid_pos_reset(&c->tilt_pid);
}

void gimbal_control_reset_tilt(gimbal_control_t *c)
{
    if (c == NULL) return;
    pid_pos_reset(&c->tilt_pid);
}

void gimbal_control_update(gimbal_control_t *c,
                           bool target_valid, uint16_t target_x, uint16_t target_y,
                           bool attitude_valid, int16_t yaw_rate_dps,
                           gimbal_output_t *out)
{
    if (c == NULL || out == NULL) return;

    int32_t pan_visual = 0;
    int32_t tilt_visual = 0;
    int32_t pan_ff = 0;

    /* ── 视觉 PI: 目标有效时算, 丢失时复位 PI 输出 0 ── */
    if (target_valid) {
        int32_t ex = (int32_t)target_x - CAM_CX;   /* 目标在右为正 */
        int32_t ey = (int32_t)target_y - CAM_CY;   /* 目标在下为正 (图像 y 向下) */
        pan_visual = pid_pos_compute_error(&c->pan_pid, ex);
        tilt_visual = pid_pos_compute_error(&c->tilt_pid, ey);
    } else {
        pid_pos_reset(&c->pan_pid);
        pid_pos_reset(&c->tilt_pid);
    }

    /* ── IMU 前馈 (仅 pan): 载体偏航时云台反向补偿, 抵消视场扰动 ──
     * yaw_rate>0 (载体右转) → pan_ff<0 (云台左转), 保持惯性视场方向。
     * 仅姿态有效时启用, 避免未稳定角速度抖动驱动云台。 */
    if (attitude_valid) {
        int64_t ff = -(int64_t)yaw_rate_dps * (int64_t)PAN_FF_GAIN_MILLI / 1000;
        pan_ff = clamp_i32((int32_t)ff, -PAN_MAX_RPM, PAN_MAX_RPM);
    }

    /* ── 合成 + 限幅 + 方向极性 ── */
    int32_t pan_cmd = clamp_i32(pan_visual + pan_ff, -PAN_MAX_RPM, PAN_MAX_RPM);
    int32_t tilt_cmd = clamp_i32(tilt_visual, -TILT_MAX_RPM, TILT_MAX_RPM);

    out->pan_rpm = (int16_t)(pan_cmd * PAN_DIR);
    out->tilt_rpm = (int16_t)(tilt_cmd * TILT_DIR);
    out->pan_visual_rpm = (int16_t)pan_visual;
    out->tilt_visual_rpm = (int16_t)tilt_visual;
    out->pan_ff_rpm = (int16_t)pan_ff;
    out->target_x = target_valid ? (int16_t)target_x : 0;
    out->target_y = target_valid ? (int16_t)target_y : 0;
    out->target_valid = target_valid;
    out->attitude_valid = attitude_valid;
}
