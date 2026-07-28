/**
 * @file line_tracking_service.c
 * @brief 定距循迹的最小编排层。
 *
 * 每个10ms周期只执行：距离检查、灰度采样、PD计算、轮速下发和状态发布。
 * 运行期间只有达到目标编码器计数才会下发(0,0)停车。
 */
#include "service/line_tracking_service.h"
#include "control/distance_control.h"
#include "control/line_tracking_control.h"
#include "gray_sensor/gray_sensor.h"
#include "service/speed_service.h"
#include "FreeRTOS.h"
#include "queue.h"
#include <stddef.h>
#include <string.h>

/* 防止极端输入使PID内部的RPMx1000运算溢出，不属于日常调参项。 */
#define LINE_TRACKING_MAX_INPUT_RPM 1000

/** START队列中的一次性运行参数。 */
typedef struct {
    int32_t target_counts; /**< 编码器目标计数 */
    int32_t base_rpm;      /**< 循迹公共基础速度 */
} line_tracking_command_t;

/* 长度1覆盖队列只保留最新命令和最新状态，不积压历史数据。 */
static QueueHandle_t g_command_queue = NULL;
static QueueHandle_t g_state_queue = NULL;

/* control和distance对象只由TRACK任务写，不需要额外加锁。 */
static line_tracking_control_t g_line_control;
static distance_control_t g_distance_control;
static line_tracking_service_state_t g_state;
static bool g_paused = false;  /* true=直角机动期间暂停灰度PD输出 */

/** 取左右累计计数平均值作为小车前进距离，int64_t防止求和溢出。 */
static int32_t average_count(const speed_service_state_t *speed)
{
    return (int32_t)(((int64_t)speed->left_count + speed->right_count) / 2);
}

/** 原子覆盖最新状态，OLED等读取者不会消费或阻塞控制任务。 */
static void publish_state(void)
{
    (void)xQueueOverwrite(g_state_queue, &g_state);
}

bool line_tracking_service_init(void)
{
    /* 队列只创建一次，便于初始化失败时直接返回给应用层。 */
    if (g_command_queue == NULL) {
        g_command_queue = xQueueCreate(1, sizeof(line_tracking_command_t));
    }
    if (g_state_queue == NULL) {
        g_state_queue = xQueueCreate(1, sizeof(line_tracking_service_state_t));
    }
    if (g_command_queue == NULL || g_state_queue == NULL) {
        return false;
    }

    /* 清除旧命令并发布一份全零的初始停止状态。 */
    (void)xQueueReset(g_command_queue);
    line_tracking_control_init(&g_line_control);
    distance_control_init(&g_distance_control);
    memset(&g_state, 0, sizeof(g_state));
    publish_state();
    return true;
}

bool line_tracking_service_start(int32_t target_counts,
                                 int32_t base_rpm)
{
    line_tracking_command_t command = {
        .target_counts = target_counts,
        .base_rpm = base_rpm,
    };

    /* 运行期间拒绝重复START，避免距离基准和PD历史被中途重置。 */
    if (g_command_queue == NULL || target_counts <= 0 || base_rpm <= 0 ||
        base_rpm > LINE_TRACKING_MAX_INPUT_RPM ||
        line_tracking_service_is_active_snapshot()) {
        return false;
    }
    return xQueueOverwrite(g_command_queue, &command) == pdPASS;
}

void line_tracking_service_step_10ms(void)
{
    speed_service_state_t speed = {0};
    line_tracking_command_t command;

    /* 距离只读取速度任务发布的快照，不直接访问编码器硬件。 */
    (void)speed_service_get_state(&speed);

    /* 阶段1：消费START，记录编码器起点并初始化PD。 */
    if (xQueueReceive(g_command_queue, &command, 0) == pdPASS) {
        distance_control_start(&g_distance_control,
                               command.target_counts,
                               average_count(&speed));
        line_tracking_control_start(&g_line_control, command.base_rpm);
        memset(&g_state, 0, sizeof(g_state));
        g_state.target_counts = g_distance_control.target_counts;
        g_state.remaining_counts = g_distance_control.remaining;
        g_state.base_rpm = command.base_rpm;
        g_state.active = g_distance_control.active;
        g_paused = false;
    }

    /* 未启动或已经到达时不读取灰度。 */
    if (!g_state.active) {
        return;
    }

    /* 阶段2：先判断距离；到达后本周期不再运行灰度PD。 */
    if (distance_control_update(&g_distance_control,
                                average_count(&speed))) {
        (void)speed_service_set_target(0, 0);
        line_tracking_control_reset(&g_line_control);
        g_state.travelled_counts = g_distance_control.travelled;
        g_state.remaining_counts = 0;
        g_state.base_rpm = 0;
        g_state.turn_rpm = 0;
        g_state.left_target_rpm = 0;
        g_state.right_target_rpm = 0;
        g_state.active = false;
        g_state.reached = true;
        publish_state();
        return;
    }

    /* 直角机动暂停期间仍累计总距离，但不采灰度、不覆盖机动轮速。 */
    if (g_paused) {
        g_state.travelled_counts = g_distance_control.travelled;
        g_state.remaining_counts = g_distance_control.remaining;
        publish_state();
        return;
    }

    /* 阶段3：采集一帧灰度并生成左右轮目标。
     * 采样失败时sensor保持无效，control会令turn=0继续直行。 */
    gray_sensor_data_t sensor = {0};
    line_tracking_output_t output = {0};
    (void)gray_sensor_read(&sensor);

    line_tracking_control_update(&g_line_control, &sensor, &output);

    (void)speed_service_set_target(output.left_target_rpm,
                                   output.right_target_rpm);

    /* 阶段4：把本周期距离和PD结果汇总成一致快照。 */
    g_state.travelled_counts = g_distance_control.travelled;
    g_state.remaining_counts = g_distance_control.remaining;
    g_state.line_position = output.position;
    g_state.steering_error = output.steering_error;
    g_state.base_rpm = output.base_rpm;
    g_state.turn_rpm = output.turn_rpm;
    g_state.line_peak_strength = output.line_peak_strength;
    g_state.strong_channel_count = output.strong_channel_count;
    g_state.digital_mask = sensor.digital_mask;
    g_state.left_target_rpm = output.left_target_rpm;
    g_state.right_target_rpm = output.right_target_rpm;
    publish_state();
}

bool line_tracking_service_get_state(line_tracking_service_state_t *out)
{
    return g_state_queue != NULL && out != NULL &&
           xQueuePeek(g_state_queue, out, 0) == pdPASS;
}

bool line_tracking_service_is_active_snapshot(void)
{
    line_tracking_service_state_t state;
    return line_tracking_service_get_state(&state) && state.active;
}

void line_tracking_service_pause(void)
{
    g_paused = true;
}

void line_tracking_service_resume(void)
{
    g_paused = false;
    if (g_state.active && g_state.base_rpm > 0) {
        /* 保留本次距离进度，仅重启PD并恢复START时的基础速度。 */
        line_tracking_control_start(&g_line_control, g_state.base_rpm);
    }
}
