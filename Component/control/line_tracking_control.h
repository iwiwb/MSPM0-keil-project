/**
 * @file line_tracking_control.h
 * @brief 循线纯算法接口：输入灰度帧，输出差速修正turn_rpm。
 */
#ifndef LINE_TRACKING_CONTROL_H
#define LINE_TRACKING_CONTROL_H

#include <stdbool.h>
#include <stdint.h>
#include "gray_sensor/gray_sensor.h"
#include "pid/pid.h"

/* 实测全白单路强度<=417，正常/边缘黑线>=4091；控制态与预览共用。 */
#define LINE_TRACKING_CHANNEL_STRONG_MIN 1000U
#define LINE_TRACKING_STRONG_CHANNEL_MAX 4U

typedef struct {
    pid_pos_t steering_pid;       /**< 转向位置式 PID 实例 */
    int32_t kp_high_milli;        /**< 大偏差 Kp ×1000 */
    int32_t kp_low_milli;         /**< 小偏差 Kp ×1000 */
    int32_t kp_switch_threshold;  /**< 进入高 Kp 的偏差阈值 */
    int32_t kp_release_threshold; /**< 退出高 Kp 的偏差阈值 */
    bool kp_high_active;          /**< 当前是否处于高 Kp 状态 */
    int32_t base_rpm;             /**< 本次启动基础速度，用于动态计算 turn 限幅 */
    int32_t turn_limit_override_rpm; /**< >0=固定限幅，0=按 base 动态计算 */
    int32_t deadband;             /**< 位置死区，|pos|<死区时 turn=0，抑制直线小摆动 */
    int32_t position_filter_cutoff; /**< 小于此偏差时使用位置低通，0=关闭 */
    int32_t filtered_position;    /**< 位置低通内部状态 */
    int32_t turn_slew_up_rpm;    /**< turn 幅值增大时每10ms最大变化量 */
    int32_t turn_slew_down_rpm;  /**< turn 减小/反向时每10ms最大变化量 */
    bool line_was_lost;           /**< 上周期是否丢线，用于重捕无扰切换 */
    uint8_t reacquire_blend_ticks; /**< 重捕后差速平滑窗口剩余周期 */
    int32_t last_turn;            /**< 上周期有效 turn，丢线时复用以延续进弯动作 */
    int32_t last_position;        /**< 上一周期黑线位置，用于丢线方向搜索 */
    int8_t search_direction;      /**< 丢线搜索方向：+1/-1 */
    uint16_t lost_ticks;          /**< 连续丢线 10ms 周期计数 */
    bool line_ever_detected;      /**< true=本次运行曾检测到黑线 */
} line_tracking_control_t;

/** 外环结果不含基础速度和左右轮目标，避免与速度内环耦合。 */
typedef struct {
    int32_t position;       /**< 黑线加权位置，左负右正，范围约 ±7×1024 */
    int32_t steering_error; /**< PID 误差，等于 -position */
    int32_t turn_rpm;       /**< 平滑后的外环差速修正量，不包含基础速度 */
    int32_t requested_turn_rpm; /**< PID原始请求差速，用于诊断重捕过渡 */
    uint32_t line_strength;      /**< 八路黑色强度总和 */
    uint16_t line_peak_strength; /**< 单路最大黑色强度，无滞回 */
    uint8_t strong_channel_count; /**< 明确检测到黑色的通道数，无滞回 */
    bool reacquire_blending;     /**< true=正在平滑重捕后的差速变化 */
    bool sensor_valid;           /**< true=本帧传感器与标定均有效 */
    bool line_detected;     /**< true=本帧检测到黑线 */
    bool stop_required;     /**< true=丢线搜索超时，调用方应停车 */
} line_tracking_output_t;

/** 初始化控制器：装入默认 PID 参数并清零运行时状态。 */
void line_tracking_control_init(line_tracking_control_t *ctx);

/** 复位运行时状态（丢线计数、搜索方向、PID 积分项），保留 PID 参数与 base_rpm。 */
void line_tracking_control_reset(line_tracking_control_t *ctx);

/**
 * @brief 设置本次启动基础速度，据此动态计算转向限幅。
 * @note  turn_limit = base_rpm × 1.5，内轮可反转 base/2 实现急转。
 *        base 提高时转向能力自动跟上，无需写死限幅。须在 reset 后调用。
 */
void line_tracking_control_set_base_rpm(line_tracking_control_t *ctx,
                                        int32_t base_rpm);

/**
 * @brief 在线调整循迹 PID 系数（不复位内部状态）。
 * @param kp_milli/ki_milli/kd_milli  系数 ×1000
 */
void line_tracking_control_set_gain(line_tracking_control_t *ctx,
                                    int32_t kp_milli,
                                    int32_t ki_milli,
                                    int32_t kd_milli);

/**
 * @brief 设置小偏差 Kp 与高低增益切换阈值。
 * @param kp_low_milli 小偏差 Kp ×1000
 * @param threshold    进入高 Kp 的位置误差阈值，0=关闭分段增益
 * @note 退出阈值比进入阈值低 500，避免出弯时反复切换。
 */
void line_tracking_control_set_low_gain(line_tracking_control_t *ctx,
                                        int32_t kp_low_milli,
                                        int32_t threshold);

/**
 * @brief 在线设置转向输出限幅（绝对值，覆盖动态限幅）。
 * @param limit_rpm  >0 固定限幅；0 恢复 base×1.5 动态限幅。
 */
void line_tracking_control_set_turn_limit(line_tracking_control_t *ctx,
                                          int32_t limit_rpm);

/**
 * @brief 设置位置死区（调试用）。
 * @param deadband  |pos| 小于此值时 turn=0，抑制直线小摆动。0=关闭。
 */
void line_tracking_control_set_deadband(line_tracking_control_t *ctx,
                                        int32_t deadband);

/**
 * @brief 设置位置低通滤波截止偏差。
 * @param cutoff 小于此绝对偏差时滤波；0=关闭。
 */
void line_tracking_control_set_position_filter(line_tracking_control_t *ctx,
                                               int32_t cutoff);

/**
 * @brief 设置 turn 输出的非对称变化率限制。
 * @param rise_rpm  turn 幅值增大时每10ms最大变化量；0=关闭该限制
 * @param fall_rpm  turn 减小/反向时每10ms最大变化量；0=关闭该限制
 */
void line_tracking_control_set_turn_slew(line_tracking_control_t *ctx,
                                         int32_t rise_rpm,
                                         int32_t fall_rpm);

/**
 * @brief 用一帧灰度数据更新转向 PID，输出差速修正 turn_rpm。
 * @param ctx     控制器状态
 * @param sensor  本帧归一化灰度数据
 * @param out     输出：位置/误差/差速/检测标志/停车请求
 */
void line_tracking_control_update(line_tracking_control_t *ctx,
                                  const gray_sensor_data_t *sensor,
                                  line_tracking_output_t *out);

#endif /* LINE_TRACKING_CONTROL_H */
