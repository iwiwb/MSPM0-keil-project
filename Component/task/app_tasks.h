/* ============================================================================
 *   闲鱼定制 小研分享屋
 *   任何非闲鱼小研分享屋出售的均为盗版
 *   正式比赛代码绑定机器绑定芯片，任何二手出售均无效
 *   请认准正版
 * ============================================================================ */

/**
 * @file app_tasks.h
 * @brief 应用任务与定距循迹公开接口。
 *
 * 外部模块只通过本文件启动循迹或读取快照，不直接访问service/control状态。
 */
#ifndef APP_TASKS_H
#define APP_TASKS_H

#include <stdbool.h>
#include <stdint.h>

/** 左右轮目标速度和实测速度快照。 */
typedef struct {
    int32_t left_rpm;         /**< 左轮实测RPM */
    int32_t right_rpm;        /**< 右轮实测RPM */
    int32_t left_target_rpm;  /**< 左轮目标RPM */
    int32_t right_target_rpm; /**< 右轮目标RPM */
    bool stopped;             /**< true=目标、设定点和PWM均为0 */
} app_wheel_speed_t;

/** 面向OLED/UART的最小循迹状态。 */
typedef struct {
    int32_t target_counts;    /**< 目标距离计数 */
    int32_t travelled_counts; /**< 已行驶距离计数 */
    int32_t remaining_counts; /**< 剩余距离计数 */
    int32_t line_position;    /**< 黑线位置：左负、右正 */
    int32_t steering_error;   /**< PD输入误差 */
    int32_t base_rpm;         /**< 基础速度 */
    int32_t turn_rpm;         /**< 转向差速 */
    uint16_t line_peak_strength; /**< 单路最大黑色强度，无滞回 */
    uint8_t strong_channel_count; /**< 明确黑色通道数，无滞回 */
    uint8_t digital_mask;     /**< 八路二值掩码：1=白底，0=黑线 */
    bool active;              /**< true=正在循迹 */
    bool reached;             /**< true=已经到达目标 */
} app_line_tracking_status_t;

/** 停止状态下设置手动左右轮目标；循迹运行时拒绝写入。 */
bool app_tasks_set_wheel_speed_target(int32_t left_rpm, int32_t right_rpm);

/** 读取速度服务最近发布的左右轮快照。 */
bool app_tasks_get_wheel_speed(app_wheel_speed_t *out);

/** 投递定距循迹START命令；target_counts和base_rpm必须为正。 */
bool app_tasks_start_line_tracking(int32_t target_counts, int32_t base_rpm);

/** 读取循迹服务最近发布的状态快照。 */
bool app_tasks_get_line_tracking_status(app_line_tracking_status_t *out);

/** 初始化服务、创建全部应用任务并启动FreeRTOS调度器。 */
void app_tasks_start(void);

#endif /* APP_TASKS_H */
