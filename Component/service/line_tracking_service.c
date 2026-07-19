#include "service/line_tracking_service.h"
#include "control/distance_control.h"
#include "control/line_tracking_control.h"
#include "service/speed_service.h"
#include "FreeRTOS.h"
#include "queue.h"
#include <stddef.h>
#include <string.h>

typedef enum {
    LINE_TRACK_CMD_START = 0,
    LINE_TRACK_CMD_ABORT
} line_tracking_cmd_type_t;

typedef struct {
    line_tracking_cmd_type_t type;
    int32_t target_counts;
    int32_t brake_margin;
} line_tracking_cmd_t;

static QueueHandle_t g_command_queue = NULL;
static QueueHandle_t g_state_queue = NULL;
static line_tracking_control_t g_line_control;
static distance_control_t g_distance_control;
static line_tracking_service_state_t g_state;
static int32_t g_last_average_count = 0;
static uint16_t g_no_progress_ticks = 0U;
static uint32_t g_run_ticks = 0U;

#define LINE_NO_PROGRESS_LIMIT_TICKS 100U
#define LINE_MAX_RUN_TICKS          6000U

static int32_t average_count(const speed_service_state_t *speed)
{
    return (int32_t)(((int64_t)speed->left_count + speed->right_count) / 2);
}

static void publish_state(const gray_sensor_data_t *sensor,
                          const line_tracking_output_t *line)
{
    if (sensor != NULL) {
        memcpy(g_state.raw, sensor->raw, sizeof(g_state.raw));
        memcpy(g_state.normalized, sensor->normalized,
               sizeof(g_state.normalized));
        g_state.digital_mask = sensor->digital_mask;
    }
    if (line != NULL) {
        g_state.line_position = line->position;
        g_state.steering_error = line->steering_error;
        g_state.base_rpm = line->base_rpm;
        g_state.turn_rpm = line->turn_rpm;
        g_state.left_target_rpm = line->left_target_rpm;
        g_state.right_target_rpm = line->right_target_rpm;
        g_state.line_strength = line->line_strength;
        g_state.sensor_valid = line->sensor_valid;
        g_state.line_detected = line->line_detected;
    }

    g_state.target_counts = g_distance_control.target_counts;
    g_state.travelled_counts = g_distance_control.travelled;
    g_state.remaining_counts = g_distance_control.remaining;
    (void)xQueueOverwrite(g_state_queue, &g_state);
}

static void stop_tracking(line_tracking_fault_t fault,
                          bool reached,
                          bool aborted)
{
    if (fault != LINE_TRACK_FAULT_NONE) {
        speed_service_emergency_stop();
    } else {
        (void)speed_service_set_target(0, 0);
    }
    if (!reached) {
        distance_control_abort(&g_distance_control);
    }
    line_tracking_control_reset(&g_line_control);
    g_state.active = false;
    g_state.reached = reached;
    g_state.aborted = aborted;
    g_state.fault = fault;
    g_state.base_rpm = 0;
    g_state.turn_rpm = 0;
    g_state.left_target_rpm = 0;
    g_state.right_target_rpm = 0;
}

bool line_tracking_service_init(void)
{
    if (g_command_queue == NULL) {
        g_command_queue = xQueueCreate(1, sizeof(line_tracking_cmd_t));
    }
    if (g_state_queue == NULL) {
        g_state_queue = xQueueCreate(1, sizeof(line_tracking_service_state_t));
    }
    if (g_command_queue == NULL || g_state_queue == NULL) {
        return false;
    }

    line_tracking_control_init(&g_line_control);
    distance_control_init(&g_distance_control);
    memset(&g_state, 0, sizeof(g_state));
    g_last_average_count = 0;
    g_no_progress_ticks = 0U;
    g_run_ticks = 0U;
    publish_state(NULL, NULL);
    return true;
}

bool line_tracking_service_start(int32_t target_counts,
                                 int32_t brake_margin)
{
    line_tracking_cmd_t command = {
        .type = LINE_TRACK_CMD_START,
        .target_counts = target_counts,
        .brake_margin = brake_margin,
    };

    if (g_command_queue == NULL || target_counts <= 0 || brake_margin < 0) {
        return false;
    }
    return (xQueueOverwrite(g_command_queue, &command) == pdPASS);
}

bool line_tracking_service_abort(void)
{
    line_tracking_cmd_t command = {.type = LINE_TRACK_CMD_ABORT};
    if (g_command_queue == NULL) {
        return false;
    }
    return (xQueueOverwrite(g_command_queue, &command) == pdPASS);
}

void line_tracking_service_step_10ms(void)
{
    gray_sensor_data_t sensor = {0};
    line_tracking_output_t line = {0};
    speed_service_state_t speed = {0};
    bool sensor_ok = gray_sensor_read(&sensor);
    bool speed_ok = speed_service_get_state(&speed);
    line_tracking_cmd_t command;

    if (g_command_queue != NULL &&
        xQueueReceive(g_command_queue, &command, 0) == pdPASS) {
        if (command.type == LINE_TRACK_CMD_ABORT) {
            stop_tracking(LINE_TRACK_FAULT_NONE, false, true);
        } else if (!speed_ok) {
            stop_tracking(LINE_TRACK_FAULT_SPEED_STATE, false, false);
        } else if (!sensor.adc_ok) {
            stop_tracking(LINE_TRACK_FAULT_ADC, false, false);
        } else if (!sensor_ok || sensor.valid_mask != 0xFFU ||
                   !GRAY_SENSOR_CALIBRATION_READY) {
            stop_tracking(LINE_TRACK_FAULT_CALIBRATION, false, false);
        } else {
            distance_control_start_progress(&g_distance_control,
                                            command.target_counts,
                                            command.brake_margin,
                                            average_count(&speed));
            speed_service_clear_emergency_stop();
            line_tracking_control_reset(&g_line_control);
            g_last_average_count = average_count(&speed);
            g_no_progress_ticks = 0U;
            g_run_ticks = 0U;
            g_state.active = distance_control_is_active(&g_distance_control);
            g_state.reached = distance_control_is_reached(&g_distance_control);
            g_state.aborted = false;
            g_state.fault = LINE_TRACK_FAULT_NONE;
            if (!g_state.active) {
                (void)speed_service_set_target(0, 0);
            }
        }
    }

    if (g_state.active) {
        int32_t current_average = speed_ok ? average_count(&speed) : 0;
        if (!speed_ok) {
            stop_tracking(LINE_TRACK_FAULT_SPEED_STATE, false, false);
        } else if (++g_run_ticks > LINE_MAX_RUN_TICKS) {
            stop_tracking(LINE_TRACK_FAULT_PROGRESS, false, false);
        } else if (current_average == g_last_average_count &&
                   (g_state.left_target_rpm != 0 ||
                    g_state.right_target_rpm != 0) &&
                   ++g_no_progress_ticks > LINE_NO_PROGRESS_LIMIT_TICKS) {
            stop_tracking(LINE_TRACK_FAULT_PROGRESS, false, false);
        } else if (distance_control_update_progress(
                       &g_distance_control, current_average)) {
            stop_tracking(LINE_TRACK_FAULT_NONE, true, false);
        } else if (!sensor.adc_ok) {
            stop_tracking(LINE_TRACK_FAULT_ADC, false, false);
        } else if (!sensor_ok || sensor.valid_mask != 0xFFU ||
                   !GRAY_SENSOR_CALIBRATION_READY) {
            stop_tracking(LINE_TRACK_FAULT_CALIBRATION, false, false);
        } else {
            line_tracking_control_update(&g_line_control, &sensor, &line);
            if (line.stop_required) {
                stop_tracking(line.sensor_valid ? LINE_TRACK_FAULT_LOST :
                              LINE_TRACK_FAULT_CALIBRATION,
                              false, false);
            } else {
                (void)speed_service_set_target(line.left_target_rpm,
                                               line.right_target_rpm);
            }
        }

        if (g_state.active && speed_ok) {
            if (current_average != g_last_average_count) {
                g_no_progress_ticks = 0U;
            }
            g_last_average_count = current_average;
        }
    } else {
        /* 停止状态只发布原始预览，不推进PID、丢线计数或搜索状态。 */
        line.sensor_valid = sensor.adc_ok &&
                            sensor.valid_mask == 0xFFU &&
                            GRAY_SENSOR_CALIBRATION_READY;
        line.line_detected = line.sensor_valid &&
                             sensor.digital_mask != 0xFFU;
    }

    publish_state(&sensor, &line);
}

bool line_tracking_service_get_state(line_tracking_service_state_t *out)
{
    if (g_state_queue == NULL || out == NULL ||
        xQueuePeek(g_state_queue, out, 0) != pdPASS) {
        return false;
    }
    return true;
}

bool line_tracking_service_is_active_snapshot(void)
{
    line_tracking_service_state_t state;
    return line_tracking_service_get_state(&state) && state.active;
}
