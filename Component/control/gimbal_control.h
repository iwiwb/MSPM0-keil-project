/**
 * @file    gimbal_control.h
 * @brief   云台视觉追踪 + IMU 前馈 纯算法层
 *
 * @details 对称 yaw_control.c: 不依赖 FreeRTOS/队列/电机驱动, 可单元测试。
 *          算法:
 *          - 视觉 PI (位置式): 像素误差 ex/ey → pan/tilt 视觉转速 (慢, 追目标)。
 *          - IMU yaw 角速度前馈 (仅 pan): -yaw_rate×gain → pan 前馈转速 (快, 抗载体偏航扰动)。
 *          - 合成限幅 → 电机目标 RPM, 方向极性由 PAN_DIR/TILT_DIR 统一翻转。
 *
 *          目标丢失时复位 PI (视觉输出 0), 前馈仍工作 (姿态有效时), 云台保持惯性稳定。
 *          IMU 未稳定时前馈 0, 仅视觉 PI, 避免未稳定角速度抖动驱动云台。
 *
 * @note   单位: 像素误差 (px), 角速度 (°/s), 输出 RPM。PID 系数 milli (×1000)。
 */
#ifndef GIMBAL_CONTROL_H
#define GIMBAL_CONTROL_H

#include <stdint.h>
#include <stdbool.h>
#include "pid/pid.h"

/** 云台算法单次输出。 */
typedef struct {
    int16_t pan_rpm;           /**< 偏航电机最终目标转速 (含方向极性) */
    int16_t tilt_rpm;          /**< 俯仰电机最终目标转速 (含方向极性) */
    int16_t pan_visual_rpm;    /**< 视觉 PI 输出 (前馈+方向前) */
    int16_t tilt_visual_rpm;
    int16_t pan_ff_rpm;        /**< IMU 前馈输出 (前馈+方向前) */
    int16_t target_x;          /**< 最新目标像素 x (无效时 0) */
    int16_t target_y;
    bool target_valid;         /**< 目标有效 (未超时) */
    bool attitude_valid;       /**< 姿态有效 (前馈可用) */
} gimbal_output_t;

/** 云台控制器运行时状态 (含两个 PID 实例)。 */
typedef struct {
    pid_pos_t pan_pid;
    pid_pos_t tilt_pid;
} gimbal_control_t;

/** 初始化云台控制器: 装入默认 PID 参数并复位。 */
void gimbal_control_init(gimbal_control_t *c);

/** 复位云台控制器: 清两个 PID 状态。 */
void gimbal_control_reset(gimbal_control_t *c);

/** 仅复位俯仰 PI；安全限位或故障时不影响偏航控制。 */
void gimbal_control_reset_tilt(gimbal_control_t *c);

/** 执行一次云台算法计算 (建议 100Hz, 与 gimbal_service 节拍一致)。
 *  @param c               控制器
 *  @param target_valid    目标是否有效 (摄像头有帧且未超时)
 *  @param target_x/y      目标像素坐标 (target_valid=true 时有效)
 *  @param attitude_valid  IMU 姿态是否有效 (前馈门控)
 *  @param yaw_rate_dps    IMU yaw 角速度 (°/s, 载体偏航率)
 *  @param out             输出 */
void gimbal_control_update(gimbal_control_t *c,
                           bool target_valid, uint16_t target_x, uint16_t target_y,
                           bool attitude_valid, int16_t yaw_rate_dps,
                           gimbal_output_t *out);

#endif /* GIMBAL_CONTROL_H */
