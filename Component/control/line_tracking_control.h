/**
 * @file line_tracking_control.h
 * @brief 最小八路灰度循迹PD控制器接口。
 *
 * 输入为一帧已归一化灰度数据，输出为可直接交给速度环的左右轮RPM目标。
 * 本模块不依赖FreeRTOS、编码器或电机驱动。
 */
#ifndef LINE_TRACKING_CONTROL_H
#define LINE_TRACKING_CONTROL_H

#include <stdint.h>
#include "gray_sensor/gray_sensor.h"
#include "pid/pid.h"

/** 跨周期保留的最小控制状态。 */
typedef struct {
    pid_pos_t steering_pid; /**< 转向位置式PD，Ki固定为0 */
    int32_t base_rpm;       /**< START时保存的公共基础速度 */
} line_tracking_control_t;

/** 单个灰度周期的控制输出。 */
typedef struct {
    int32_t position;         /**< 黑线位置：左负、右正，理论约±7168 */
    int32_t steering_error;   /**< PD误差，等于-position */
    int32_t base_rpm;         /**< 左右轮公共基础速度 */
    int32_t turn_rpm;         /**< PD产生的差速修正 */
    uint16_t line_peak_strength; /**< 单路最大黑色强度 */
    uint8_t strong_channel_count; /**< 达到强黑阈值的通道数 */
    int32_t left_target_rpm;  /**< base-turn */
    int32_t right_target_rpm; /**< base+turn */
} line_tracking_output_t;

/** 装载Kp/Kd并初始化控制器。 */
void line_tracking_control_init(line_tracking_control_t *ctx);

/** 清除基础速度和PD历史误差。 */
void line_tracking_control_reset(line_tracking_control_t *ctx);

/** 开始一次循迹，并根据基础速度计算turn限幅。 */
void line_tracking_control_start(line_tracking_control_t *ctx,
                                 int32_t base_rpm);

/**
 * 根据一帧灰度数据计算左右轮目标。
 * 无明显黑线或传感器帧无效时turn=0，车辆按base继续直行。
 */
void line_tracking_control_update(line_tracking_control_t *ctx,
                                  const gray_sensor_data_t *sensor,
                                  line_tracking_output_t *out);

#endif /* LINE_TRACKING_CONTROL_H */
