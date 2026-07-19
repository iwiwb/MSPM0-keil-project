/**
 * @file    distance_service.c
 * @brief   距离控制服务层实现。
 *
 * @details 本模块独占距离控制状态机和命令队列；从 speed_service 读取
 *          编码器累计计数快照，并将距离算法生成的速度目标下发给速度环。
 */
#include "service/distance_service.h"
#include "control/distance_control.h"
#include "service/speed_service.h"
#include "FreeRTOS.h"
#include "queue.h"
#include <stddef.h>

typedef enum {
    DISTANCE_CMD_START = 0,
    DISTANCE_CMD_ABORT
} distance_cmd_type_t;

typedef struct {
    distance_cmd_type_t type;
    int32_t target_counts;
    int32_t cruise_rpm;
    int32_t brake_margin;
} distance_cmd_t;

static QueueHandle_t g_distance_cmd_queue = NULL;
static QueueHandle_t g_distance_state_queue = NULL;
static distance_control_t g_distance_ctrl;

static void distance_service_publish_snapshot(void)
{
    distance_service_state_t state = {
        .target_counts = g_distance_ctrl.target_counts,
        .travelled_counts = g_distance_ctrl.travelled,
        .remaining_counts = g_distance_ctrl.remaining,
        .cruise_rpm = g_distance_ctrl.cruise_rpm,
        .active = distance_control_is_active(&g_distance_ctrl),
        .reached = distance_control_is_reached(&g_distance_ctrl),
    };
    (void)xQueueOverwrite(g_distance_state_queue, &state);
}

bool distance_service_init(void)
{
    if (g_distance_cmd_queue == NULL) {
        g_distance_cmd_queue = xQueueCreate(1, sizeof(distance_cmd_t));
    }
    if (g_distance_state_queue == NULL) {
        g_distance_state_queue = xQueueCreate(1, sizeof(distance_service_state_t));
    }
    if (g_distance_cmd_queue == NULL || g_distance_state_queue == NULL) {
        return false;
    }

    distance_control_init(&g_distance_ctrl);
    distance_service_publish_snapshot();
    return true;
}

bool distance_service_start(int32_t target_counts, int32_t cruise_rpm,
                            int32_t brake_margin)
{
    distance_cmd_t cmd = {
        .type = DISTANCE_CMD_START,
        .target_counts = target_counts,
        .cruise_rpm = cruise_rpm,
        .brake_margin = brake_margin,
    };

    if (g_distance_cmd_queue == NULL) {
        return false;
    }
    return (xQueueOverwrite(g_distance_cmd_queue, &cmd) == pdPASS);
}

bool distance_service_abort(void)
{
    distance_cmd_t cmd = {
        .type = DISTANCE_CMD_ABORT,
    };

    if (g_distance_cmd_queue == NULL) {
        return false;
    }
    return (xQueueOverwrite(g_distance_cmd_queue, &cmd) == pdPASS);
}

void distance_service_step_10ms(void)
{
    speed_service_state_t speed_state;
    if (!speed_service_get_state(&speed_state)) {
        return;
    }

    int32_t current_avg = (speed_state.left_count + speed_state.right_count) / 2;
    distance_cmd_t cmd;
    if (g_distance_cmd_queue != NULL &&
        xQueueReceive(g_distance_cmd_queue, &cmd, 0) == pdPASS) {
        if (cmd.type == DISTANCE_CMD_ABORT) {
            distance_control_abort(&g_distance_ctrl);
            (void)speed_service_set_target(0, 0);
            distance_service_publish_snapshot();
            return;
        }

        distance_control_start(&g_distance_ctrl,
                               cmd.target_counts,
                               cmd.cruise_rpm,
                               cmd.brake_margin,
                               current_avg);
    }

    if (distance_control_is_active(&g_distance_ctrl)) {
        int32_t left_rpm = 0;
        int32_t right_rpm = 0;
        (void)distance_control_update(&g_distance_ctrl, current_avg,
                                      &left_rpm, &right_rpm);
        (void)speed_service_set_target(left_rpm, right_rpm);
    }

    distance_service_publish_snapshot();
}

bool distance_service_get_state(distance_service_state_t *out)
{
    if (g_distance_state_queue == NULL || out == NULL ||
        xQueuePeek(g_distance_state_queue, out, 0) != pdPASS) {
        return false;
    }
    return true;
}

bool distance_service_is_active_snapshot(void)
{
    distance_service_state_t state;
    return distance_service_get_state(&state) && state.active;
}
