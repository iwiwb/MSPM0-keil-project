/**
 * @file    gimbal_service.h
 * @brief   云台追踪 service 层接口: FreeRTOS 适配 + 状态队列 + 下发。
 *
 * @details 对称 yaw_loop_service.c: 持有 gimbal_control 纯算法控制器,
 *          每 10ms 读取摄像头目标 (uart3) + IMU 姿态/角速度 (attitude_service),
 *          调 gimbal_control_update 算法, 再经 f32c 下发两台电机速度。
 *          状态队列模块私有, 外部通过 getter 只读访问。
 */
#ifndef GIMBAL_SERVICE_H
#define GIMBAL_SERVICE_H

#include <stdint.h>
#include <stdbool.h>

/** 云台状态快照 (对外只读)。 */
typedef struct {
    int16_t pan_rpm;           /**< 偏航电机目标转速 */
    int16_t tilt_rpm;          /**< 俯仰电机目标转速 */
    int16_t pan_visual_rpm;    /**< 视觉 PI 输出 */
    int16_t tilt_visual_rpm;
    int16_t pan_ff_rpm;        /**< IMU 前馈输出 */
    uint16_t target_x;         /**< 目标像素 x (无效时 0) */
    uint16_t target_y;
    bool target_valid;         /**< 目标有效 */
    bool attitude_valid;       /**< 姿态有效 */
} gimbal_status_t;

/** 初始化云台 service: 创建状态队列, 初始化控制器。成功返回 true。 */
bool gimbal_service_init(void);

/** 10ms 节拍入口: 读摄像头+姿态 → 算法 → 下发两台电机速度 → 发布状态。
 *  内部 f32c 下发含 2×1ms 帧间隔, 总耗时约 2ms, 在 10ms 周期内。 */
void gimbal_service_step_10ms(void);

/** 只读取出最新云台状态快照; 失败返回 false。 */
bool gimbal_service_get_status(gimbal_status_t *out);

#endif /* GIMBAL_SERVICE_H */
