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

/** 对外姿态快照。valid=false表示MPU未稳定或通信故障。 */
typedef struct {
    int32_t pitch_deg10;      /**< 俯仰角×10，单位0.1° */
    int32_t roll_deg10;       /**< 横滚角×10 */
    int32_t yaw_deg10;        /**< 偏航角×10（已减去零点偏移） */
    bool valid;               /**< true=MPU已稳定且数据有效 */
} app_attitude_t;

/** yaw角闭环目标。角度单位均为0.1°（deg10）。 */
typedef struct {
    int32_t base_speed_rpm;   /**< 基准速度RPM */
    int32_t target_yaw_deg10; /**< 目标偏航角×10，自动归一化到±180° */
} app_yaw_target_t;

/** yaw闭环状态快照。 */
typedef struct {
    int32_t base_speed_rpm;      /**< 当前基准速度RPM */
    int32_t target_yaw_deg10;    /**< 当前目标偏航角×10 */
    int32_t current_yaw_deg10;   /**< 当前实际偏航角×10 */
    int32_t error_yaw_deg10;     /**< 控制误差×10 */
    int32_t turn_rpm;            /**< yaw环输出差速转向量RPM */
    bool enabled;                /**< true=yaw闭环已使能 */
    bool settled;                /**< true=已进入到位保持区 */
    bool speed_ff_enable;        /**< true=请求速度环启用低速前馈 */
    bool attitude_valid;         /**< true=本控制周期姿态可用 */
} app_yaw_status_t;

/** 停止状态下设置手动左右轮目标；循迹运行时拒绝写入。 */
bool app_tasks_set_wheel_speed_target(int32_t left_rpm, int32_t right_rpm);

/** 读取速度服务最近发布的左右轮快照。 */
bool app_tasks_get_wheel_speed(app_wheel_speed_t *out);

/** 投递定距循迹START命令；target_counts和base_rpm必须为正。 */
bool app_tasks_start_line_tracking(int32_t target_counts, int32_t base_rpm);

/** 读取循迹服务最近发布的状态快照。 */
bool app_tasks_get_line_tracking_status(app_line_tracking_status_t *out);

/** 读取最新姿态快照（只读peek）。 */
bool app_tasks_get_attitude(app_attitude_t *out);

/** 设置yaw闭环目标。 */
bool app_tasks_set_yaw_target(int32_t base_speed_rpm, int32_t target_yaw_deg10);

/** 等待yaw到位且两轮停止。0=非阻塞轮询。返回0=到位或超时，1=未到位。 */
int app_tasks_wait_yaw_settled(uint32_t timeout_ms);

/** 读取yaw闭环状态快照。 */
bool app_tasks_get_yaw_status(app_yaw_status_t *out);

/** 初始化服务、创建全部应用任务并启动FreeRTOS调度器。 */
void app_tasks_start(void);

#endif /* APP_TASKS_H */
