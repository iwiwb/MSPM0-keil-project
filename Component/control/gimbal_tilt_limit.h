/**
 * @file    gimbal_tilt_limit.h
 * @brief   俯仰机械角安全区与多圈位置目标积分（纯算法）
 */
#ifndef GIMBAL_TILT_LIMIT_H
#define GIMBAL_TILT_LIMIT_H

#include <stdint.h>
#include <stdbool.h>

/** 原禁区 230°~320° 两侧各留 10°，允许圆弧为 330°→0°→220°。 */
#define GIMBAL_TILT_SAFE_HIGH_START_DEG10  3300
#define GIMBAL_TILT_SAFE_LOW_END_DEG10     2200
#define GIMBAL_TILT_SAFE_ARC_DEG10         2500
/** 位置模式初始限速。30RPM=180°/s，10°余量约对应55ms。 */
#define GIMBAL_TILT_POSITION_MAX_RPM       30

typedef struct {
    int32_t safe_min_total_deg10;
    int32_t safe_max_total_deg10;
    int64_t target_q5;      /**< 1/5 deg10 = 0.02°，避免低速积分截断 */
    uint16_t mapping_offset_deg10; /**< mechanical-total 的模360°偏移 */
    bool initialized;
} gimbal_tilt_limit_t;

/** 当前机械角是否处于含余量的允许圆弧。 */
bool gimbal_tilt_mechanical_is_safe(uint16_t mechanical_deg10);

/** 以静止时同步读取的机械角/总角建立连续安全区。 */
bool gimbal_tilt_limit_init(gimbal_tilt_limit_t *limit,
                            uint16_t mechanical_deg10,
                            int32_t total_deg10);

/** 总角反馈是否仍在本次启动建立的连续安全区。 */
bool gimbal_tilt_total_is_safe(const gimbal_tilt_limit_t *limit,
                               int32_t total_deg10);

/** 检查机械角与总角映射是否仍和启动时一致。 */
bool gimbal_tilt_mapping_is_consistent(const gimbal_tilt_limit_t *limit,
                                       uint16_t mechanical_deg10,
                                       int32_t total_deg10,
                                       uint16_t tolerance_deg10);

/** 100Hz 下把视觉输出 RPM 积分为多圈位置目标并钳位。
 *  @param hit_low/high 目标试图越过对应软限位。 */
int32_t gimbal_tilt_limit_update(gimbal_tilt_limit_t *limit,
                                 int16_t requested_rpm,
                                 bool *hit_low, bool *hit_high);

/** 两个单圈机械角的最小圆周差绝对值，单位 0.1°。 */
uint16_t gimbal_tilt_circular_diff_deg10(uint16_t a, uint16_t b);

#endif /* GIMBAL_TILT_LIMIT_H */
