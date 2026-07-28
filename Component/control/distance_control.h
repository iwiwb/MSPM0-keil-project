/**
 * @file distance_control.h
 * @brief 编码器距离进度计算接口。
 *
 * 本模块只比较编码器计数，不生成轮速，也不访问FreeRTOS或硬件。
 */
#ifndef DISTANCE_CONTROL_H
#define DISTANCE_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

/** 一次定距运行的全部状态。 */
typedef struct {
    int32_t target_counts; /**< 目标距离，使用编码器平均累计计数 */
    int32_t start_average; /**< START时左右累计计数的平均值 */
    int32_t travelled;     /**< 已行驶计数的绝对值 */
    int32_t remaining;     /**< 剩余计数，到达后为0 */
    bool active;           /**< true=正在累计距离 */
    bool reached;          /**< true=travelled已达到target */
} distance_control_t;

/** 清零距离控制状态。 */
void distance_control_init(distance_control_t *ctx);

/** 保存目标距离和当前编码器基准，开始一次距离累计。 */
void distance_control_start(distance_control_t *ctx,
                            int32_t target_counts,
                            int32_t current_average);

/**
 * 使用最新编码器平均值更新进度。
 * @return true=本周期首次达到目标；false=尚未到达或未启动。
 */
bool distance_control_update(distance_control_t *ctx,
                             int32_t current_average);

#endif /* DISTANCE_CONTROL_H */
