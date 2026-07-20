/* ============================================================================
 *   闲鱼定制 小研分享屋
 *   任何非闲鱼小研分享屋出售的均为盗版
 *   正式比赛代码绑定机器绑定芯片，任何二手出售均无效
 *   请认准正版
 * ============================================================================ */

/**
 * @file    app_tasks.h
 * @brief   应用层 FreeRTOS 任务与对外控制/状态接口。
 *
 * @details 本文件定义应用层对外暴露的全部数据结构和控制/状态接口。
 *          外部调用方（OLED、调试串口、按键逻辑）只需包含本头文件，
 *          无需感知 service/control/pid 各层的内部类型与队列句柄。
 *
 *          分层约定（详见 docs/灰度循迹工程总结.md）：
 *          app_tasks -> service(FreeRTOS 适配) -> control(纯算法) -> pid
 *
 *          使用示例：
 *          @code
 *          // 以 20 RPM 基础速度循迹 10000 编码器计数
 *          app_tasks_start_line_tracking(10000, 20);
 *          // 运行中按 PB21 中止
 *          app_tasks_abort_line_tracking();
 *          // 手动直行
 *          app_tasks_set_wheel_speed_target(30, 30);
 *          // 停止
 *          app_tasks_set_wheel_speed_target(0, 0);
 *          @endcode
 */
#ifndef APP_TASKS_H
#define APP_TASKS_H

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief  对外两轮速度快照。
 *         不包含 PWM/PID 内部状态，只暴露目标与实测 RPM。
 */
typedef struct {
    int32_t left_rpm;         /**< 左轮实测速度 (RPM) */
    int32_t right_rpm;        /**< 右轮实测速度 (RPM) */
    int32_t left_target_rpm;  /**< 左轮目标速度 (RPM) */
    int32_t right_target_rpm; /**< 右轮目标速度 (RPM) */
    bool stopped;             /**< true=两轮已完全停稳（目标、设定点、PWM 均归零） */
} app_wheel_speed_t;

/**
 * @brief  循迹故障码（应用层镜像，不依赖 service 内部枚举）。
 *         取值与 line_tracking_service 的故障枚举一一对应。
 */
typedef enum {
    APP_LINE_TRACK_FAULT_NONE = 0,        /**< 无故障 */
    APP_LINE_TRACK_FAULT_ADC,             /**< ADC 转换超时 */
    APP_LINE_TRACK_FAULT_CALIBRATION,     /**< 标定跨度无效或未标定 */
    APP_LINE_TRACK_FAULT_LOST,            /**< 丢线搜索超时 */
    APP_LINE_TRACK_FAULT_SPEED_STATE,     /**< 速度服务状态不可用 */
    APP_LINE_TRACK_FAULT_PROGRESS         /**< 无编码器进度或运行超时 */
} app_line_tracking_fault_t;

/**
 * @brief  对外循迹状态快照。
 *         不暴露 service 内部的 raw/normalized 等调试字段。
 */
typedef struct {
    int32_t target_counts;            /**< 本次目标编码器计数 */
    int32_t travelled_counts;         /**< 已行驶编码器计数 */
    int32_t remaining_counts;         /**< 剩余编码器计数 */
    int32_t line_position;            /**< 黑线加权位置（左负右正，约 ±7×1024） */
    int32_t base_rpm;                 /**< 两轮公共基础速度 (RPM) */
    int32_t turn_rpm;                 /**< 循迹外环差速修正量 (RPM) */
    bool active;                      /**< true=循迹运行中 */
    bool reached;                     /**< true=已到达目标距离并制动 */
    bool output_valid;                /**< true=本周期 base/turn 可供胶水层合成 */
    bool line_detected;               /**< true=本周期检测到黑线 */
    app_line_tracking_fault_t fault;  /**< 当前故障码 */
    int32_t selected_distance_counts; /**< PA18 当前选择的距离档位（计数） */
    uint32_t control_overruns;        /**< 10ms 节拍通知积压累计次数 */
} app_line_tracking_status_t;

/**
 * @brief  设置左右轮目标速度（手动模式）。
 * @param  left_rpm  左轮目标 RPM（正=前进，负=后退，0=停止）
 * @param  right_rpm 右轮目标 RPM
 * @return true=目标已接受并写入速度服务
 * @note   仅在 IDLE 或手动模式可用；定距/循迹运行中调用会被仲裁拒绝。
 *         目标非零时自动解除紧急制动锁存。
 */
bool app_tasks_set_wheel_speed_target(int32_t left_rpm, int32_t right_rpm);

/**
 * @brief  获取两轮速度快照。
 * @param  out  输出缓冲区（非空）
 * @return true=成功获取
 */
bool app_tasks_get_wheel_speed(app_wheel_speed_t *out);

/**
 * @brief  从任务上下文启动定距循线。
 * @param  target_counts 本次行驶的编码器目标计数，必须大于 0
 * @param  base_rpm      两轮公共基础速度，循迹外环只在此基础上叠加差速
 * @return true=已占用循迹模式并投递 START 命令
 * @note   仅在 IDLE 时可启动；新的显式 START 命令允许解除上一次故障
 *         留下的紧急制动锁存。制动余量属 service 内部策略，不在此暴露。
 */
bool app_tasks_start_line_tracking(int32_t target_counts, int32_t base_rpm);

/**
 * @brief  请求中止当前循迹。
 * @return true=已投递 ABORT 命令；service 在下一个 10ms 周期消费。
 * @note   仅在循迹模式有效；其它模式调用返回 false。
 */
bool app_tasks_abort_line_tracking(void);

/**
 * @brief  获取循迹状态快照（含 PA18 距离档位与节拍超期计数）。
 * @param  out  输出缓冲区（非空）
 * @return true=成功获取
 */
bool app_tasks_get_line_tracking_status(app_line_tracking_status_t *out);

/**
 * @brief  创建所有 FreeRTOS 任务并启动调度器。
 * @note   成功后不返回。应在 GPIO/时钟/外设硬件初始化完成后调用。
 *         控制链节拍由 TIMG12 10ms 中断驱动：
 *         GRAY_CTRL(3) 先更新外环目标，再通知 SPD_LOOP(4) 执行速度内环。
 *         任一 service 初始化或任务创建失败则立即制动并停在死循环。
 */
void app_tasks_start(void);

#endif /* APP_TASKS_H */
