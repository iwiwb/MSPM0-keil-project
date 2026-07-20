/**
 * @file line_tracking_control.h
 * @brief 灰度循迹纯控制算法接口。
 *
 * @details 输入一帧灰度数据，输出动态基础速度、转向差速和最终左右轮
 * 目标；不依赖FreeRTOS、编码器、电机驱动或速度服务。
 */
#ifndef LINE_TRACKING_CONTROL_H
#define LINE_TRACKING_CONTROL_H

#include <stdbool.h>
#include <stdint.h>
#include "gray_sensor/gray_sensor.h"
#include "pid/pid.h"

/** 纯控制器运行时状态；所有可调参数位于line_tracking_config.h。 */
typedef struct {
    pid_pos_t steering_pid;          /**< 转向位置式PD实例 */
    int32_t requested_base_rpm;      /**< START请求的直线基础速度 */
    int32_t current_base_rpm;        /**< 弯道调速后的当前基础速度 */
    int32_t filtered_position;       /**< 位置低通内部状态 */
    int32_t last_position;           /**< 上一有效黑线位置 */
    int32_t last_turn;               /**< 上周期turn，供丢线和重捕复用 */
    int32_t last_left_target_rpm;    /**< 轮速加速整形的左轮历史 */
    int32_t last_right_target_rpm;   /**< 轮速加速整形的右轮历史 */
    uint16_t lost_ticks;             /**< 连续丢线10ms周期数 */
    uint16_t corner_recovery_ticks;  /**< 弯道速度保持剩余周期 */
    uint8_t reacquire_blend_ticks;   /**< 重捕turn平滑剩余周期 */
    uint8_t release_stable_ticks;    /**< 连续满足方向解锁条件的周期数 */
    int8_t search_direction;         /**< 最近明确黑线方向：-1/+1 */
    int8_t corner_turn_sign;         /**< 丢线后锁存的turn符号：-1/+1 */
    bool kp_high_active;             /**< 当前是否使用大偏差Kp */
    bool steering_line_was_lost;     /**< 上周期丢线，触发turn重捕平滑 */
    bool motion_line_was_lost;       /**< 丢线后重捕，触发弯速保持 */
    bool corner_direction_locked;    /**< true=尚未确认完成本次过弯 */
    bool line_ever_detected;         /**< 本次运行是否曾检测到黑线 */
} line_tracking_control_t;

/** 一帧纯控制输出，由service直接转交速度服务并发布诊断快照。 */
typedef struct {
    int32_t position;                /**< 黑线位置，左负右正，约±7×1024 */
    int32_t steering_error;          /**< PD误差，等于-position */
    int32_t base_rpm;                /**< 弯道调速后的当前基础速度 */
    int32_t turn_rpm;                /**< 平滑后的转向差速 */
    int32_t requested_turn_rpm;      /**< PD/搜索原始请求差速 */
    int32_t left_target_rpm;         /**< 加速整形后的左轮目标 */
    int32_t right_target_rpm;        /**< 加速整形后的右轮目标 */
    uint32_t line_strength;          /**< 八路黑色强度总和 */
    uint16_t line_peak_strength;     /**< 单路最大黑色强度 */
    uint8_t strong_channel_count;    /**< 明确黑色通道数 */
    bool reacquire_blending;         /**< true=turn正在执行重捕平滑 */
    bool sensor_valid;               /**< true=灰度帧与标定有效 */
    bool line_detected;              /**< true=本帧检测到正常宽度黑线 */
    bool stop_required;              /**< true=控制器请求service故障停车 */
} line_tracking_output_t;

/** 初始化控制器并装入line_tracking_config.h中的PD参数。 */
void line_tracking_control_init(line_tracking_control_t *ctx);

/** 清空本次运行的PD、丢线、弯速和轮速整形状态。 */
void line_tracking_control_reset(line_tracking_control_t *ctx);

/**
 * @brief 开始一次纯控制运行。
 * @param ctx       控制器状态
 * @param base_rpm  START请求的基础速度，必须为正
 */
void line_tracking_control_start(line_tracking_control_t *ctx,
                                 int32_t base_rpm);

/**
 * @brief 用一帧灰度更新完整循迹控制输出。
 * @note 输出顺序固定为：判线/PD -> 丢线重捕 -> 弯速 -> 左右合成 -> 加速整形。
 */
void line_tracking_control_update(line_tracking_control_t *ctx,
                                  const gray_sensor_data_t *sensor,
                                  line_tracking_output_t *out);

/**
 * @brief 无状态分析一帧灰度，仅供停止态UI/串口预览。
 * @note 不推进PD、丢线、方向锁存或轮速整形状态。
 */
void line_tracking_control_preview(const gray_sensor_data_t *sensor,
                                   line_tracking_output_t *out);

#endif /* LINE_TRACKING_CONTROL_H */
