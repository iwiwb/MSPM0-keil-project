/**
 * @file    distance_service.h
 * @brief   距离控制服务层：命令队列、状态快照与速度环适配。
 */
#ifndef DISTANCE_SERVICE_H
#define DISTANCE_SERVICE_H

#include <stdbool.h>
#include <stdint.h>

/** 距离控制对外状态快照。 */
typedef struct {
    int32_t target_counts;     /**< 目标脉冲数 */
    int32_t travelled_counts;  /**< 已行驶脉冲 */
    int32_t remaining_counts;  /**< 剩余脉冲 */
    int32_t cruise_rpm;        /**< 巡航速度 RPM */
    bool active;               /**< true=正在行驶 */
    bool reached;              /**< true=已到达或已中止并制动 */
    bool fault;                /**< true=速度状态异常并已锁存停车 */
} distance_service_state_t;

/** 初始化距离控制服务。须在 speed_service_init() 后调用。 */
bool distance_service_init(void);

/**
 * @brief 请求一次距离行驶。
 * @param target_counts 目标脉冲数，符号决定行驶方向。
 * @param cruise_rpm 巡航速度 RPM，符号应与 target_counts 一致。
 * @param brake_margin 制动余量脉冲数；到目标前该余量处开始制动。
 * @return true=命令已入队。
 */
bool distance_service_start(int32_t target_counts, int32_t cruise_rpm,
                            int32_t brake_margin);

/** 请求中止当前距离行驶并制动。 */
bool distance_service_abort(void);

/** 10ms 服务入口：处理命令、更新距离算法并下发速度目标。 */
void distance_service_step_10ms(void);

/** 读取最近一次发布的距离状态快照。 */
bool distance_service_get_state(distance_service_state_t *out);

/** 从状态快照判断是否正在执行距离行驶。 */
bool distance_service_is_active_snapshot(void);

#endif /* DISTANCE_SERVICE_H */
