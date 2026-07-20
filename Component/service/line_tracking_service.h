/**
 * @file line_tracking_service.h
 * @brief 循迹service：负责RTOS/硬件编排并发布控制与安全状态。
 */
#ifndef LINE_TRACKING_SERVICE_H
#define LINE_TRACKING_SERVICE_H

#include <stdbool.h>
#include <stdint.h>
#include "gray_sensor/gray_sensor.h"

typedef enum {
    LINE_TRACK_FAULT_NONE = 0,
    LINE_TRACK_FAULT_ADC,
    LINE_TRACK_FAULT_CALIBRATION,
    LINE_TRACK_FAULT_LOST,
    LINE_TRACK_FAULT_SPEED_STATE,
    LINE_TRACK_FAULT_PROGRESS
} line_tracking_fault_t;

/** 供app_tasks和UI只读的循迹状态快照。 */
typedef struct {
    int32_t target_counts;    /**< 本次目标编码器计数 */
    int32_t travelled_counts;  /**< 已行驶编码器计数 */
    int32_t remaining_counts;  /**< 剩余编码器计数 */
    int32_t line_position;     /**< 黑线加权位置（左负右正，约 ±7×1024） */
    int32_t steering_error;    /**< PID 误差，等于 -line_position */
    int32_t base_rpm;          /**< control弯道调速后的当前基础速度 */
    int32_t turn_rpm;          /**< 平滑后的循迹外环差速修正 */
    int32_t requested_turn_rpm; /**< PID原始请求差速 */
    uint32_t line_strength;      /**< 八路黑色强度总和 */
    uint16_t line_peak_strength; /**< 单路最大黑色强度，无滞回 */
    uint8_t strong_channel_count; /**< 明确黑色通道数，无滞回 */
    uint8_t digital_mask;        /**< 八路二值掩码：1=白底，0=黑线 */
    bool output_valid;         /**< true=本周期控制输出已成功下发 */
    bool active;               /**< true=循迹运行中 */
    bool reached;              /**< true=已到达目标距离并制动 */
    bool aborted;              /**< true=用户主动中止 */
    bool sensor_valid;         /**< true=本帧传感器与标定均有效 */
    bool line_detected;        /**< true=本帧检测到黑线 */
    bool reacquire_blending;   /**< true=重捕后的差速正在平滑 */
    line_tracking_fault_t fault; /**< 当前故障码 */
    uint16_t raw[GRAY_SENSOR_CHANNEL_COUNT];        /**< 原始 ADC 值 */
    uint16_t normalized[GRAY_SENSOR_CHANNEL_COUNT]; /**< 归一化值 */
} line_tracking_service_state_t;

/**
 * @brief  初始化循线服务：创建命令/状态队列，复位控制器与距离监督。
 * @return true=初始化成功
 */
bool line_tracking_service_init(void);

/**
 * @brief  启动定距循迹：仅接收目标编码器计数和基础轮速。
 * @param  target_counts 目标编码器计数，必须大于 0
 * @param  base_rpm      两轮公共基础速度，范围见line_tracking_config.h
 * @return true=IDLE且START命令已入队；运行中重复START返回false
 */
bool line_tracking_service_start(int32_t target_counts,
                                 int32_t base_rpm);

/**
 * @brief  请求中止当前循迹。
 * @return true=ABORT 命令已入队
 */
bool line_tracking_service_abort(void);

/**
 * @brief  10ms入口：采集灰度、调用control并向速度服务下发左右目标。
 * @note   停止状态也调用，以发布灰度预览供UI显示。
 */
void line_tracking_service_step_10ms(void);

/**
 * @brief  只读取出最新循线状态快照。
 * @param  out  输出缓冲区，非空
 * @return true=成功读取
 */
bool line_tracking_service_get_state(line_tracking_service_state_t *out);

/**
 * @brief  从状态快照判断是否正在循迹。
 * @return true=循迹运行中
 */
bool line_tracking_service_is_active_snapshot(void);

#endif /* LINE_TRACKING_SERVICE_H */
