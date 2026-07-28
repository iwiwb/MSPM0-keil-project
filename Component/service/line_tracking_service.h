/**
 * @file line_tracking_service.h
 * @brief 定距循迹编排层接口。
 *
 * 本层连接距离控制、灰度PD和速度服务，但不实现具体PID或硬件驱动。
 */
#ifndef LINE_TRACKING_SERVICE_H
#define LINE_TRACKING_SERVICE_H

#include <stdbool.h>
#include <stdint.h>

/** 最近一个10ms周期的循迹状态快照，供任务层和显示层只读。 */
typedef struct {
    int32_t target_counts;      /**< 本次目标编码器计数 */
    int32_t travelled_counts;   /**< 从START起已行驶的平均编码器计数 */
    int32_t remaining_counts;   /**< 距离目标还剩余的计数 */
    int32_t line_position;      /**< 黑线加权位置：左负、右正 */
    int32_t steering_error;     /**< PD输入误差，等于-position */
    int32_t base_rpm;           /**< 本次循迹基础速度 */
    int32_t turn_rpm;           /**< PD输出的左右轮差速修正 */
    uint16_t line_peak_strength; /**< 单路最大黑色强度，无滞回 */
    uint8_t strong_channel_count; /**< 明确黑色通道数，无滞回 */
    uint8_t digital_mask;       /**< 八路二值掩码：1=白底，0=黑线 */
    int32_t left_target_rpm;    /**< 下发给速度环的左轮目标 */
    int32_t right_target_rpm;   /**< 下发给速度环的右轮目标 */
    bool active;                /**< true=正在执行定距循迹 */
    bool reached;               /**< true=已达到目标并下发(0,0) */
} line_tracking_service_state_t;

/** 创建命令/状态队列并初始化距离控制器和循迹控制器。 */
bool line_tracking_service_init(void);

/**
 * 投递一次START命令。只有正距离、正速度且当前未运行时才接受。
 * 命令由下一个10ms周期消费。
 */
bool line_tracking_service_start(int32_t target_counts,
                                 int32_t base_rpm);

/**
 * 10ms循迹入口：消费START、检查距离、读取灰度、计算PD并发布轮速目标。
 * 运行期间唯一的正常停车条件是达到目标编码器计数。
 */
void line_tracking_service_step_10ms(void);

/** 读取最新状态快照，不消费队列内容。 */
bool line_tracking_service_get_state(line_tracking_service_state_t *out);

/** 从最新状态快照判断当前是否处于循迹运行状态。 */
bool line_tracking_service_is_active_snapshot(void);

/** 暂停灰度PD输出，直角机动期间由状态机独占速度目标。 */
void line_tracking_service_pause(void);

/** 恢复循迹，复位PD历史。 */
void line_tracking_service_resume(void);

#endif /* LINE_TRACKING_SERVICE_H */
