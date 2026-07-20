/**
 * @file line_tracking_service.c
 * @brief 循线外环的RTOS适配层。
 *
 * @details
 * 本层负责灰度采集、启动/中止命令队列、编码器定距和故障监督。
 * 与速度内环的边界刻意保持为“base_rpm + turn_rpm”：
 * - base_rpm来自公开启动API；
 * - turn_rpm来自line_tracking_control纯算法；
 * - 本层不合成左右轮目标，也不下发普通速度命令；
 * - app_tasks胶水层完成left=base-turn、right=base+turn；
 * - 故障时仍可直接锁存speed_service的紧急制动。
 */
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

/** 长度1命令队列中的消息；START一次性携带全部循线运行参数。 */
typedef struct {
    line_tracking_cmd_type_t type;
    int32_t target_counts; /* 编码器目标距离 */
    int32_t base_rpm;      /* 两轮公共基础速度，不包含循线差速 */
} line_tracking_cmd_t;

static QueueHandle_t g_command_queue = NULL;
static QueueHandle_t g_state_queue = NULL;
static line_tracking_control_t g_line_control;
static distance_control_t g_distance_control;
static line_tracking_service_state_t g_state;
/* 保存本次 START 给定的基础速度；弯道/丢线时按策略平滑降速。 */
static int32_t g_requested_base_rpm = 0;
static int32_t g_last_average_count = 0;
static uint16_t g_no_progress_ticks = 0U;
static uint16_t g_corner_recovery_ticks = 0U;
static bool g_line_was_lost = false;
static uint32_t g_run_ticks = 0U;

/* 制动余量是定距实现细节，不通过上层启动API暴露。 */
#define LINE_TRACKING_BRAKE_MARGIN_COUNTS 300
/* 限制外部基础速度，避免错误参数直接产生不合理轮速目标。 */
#define LINE_TRACKING_MAX_BASE_RPM       150
/* 10ms节拍下：1秒无编码器进度、60秒最长运行时间。 */
#define LINE_NO_PROGRESS_LIMIT_TICKS     100U
#define LINE_MAX_RUN_TICKS               6000U
/* 偏差800~2500时，基础速度从满速线性降到弯道速度。
 * 比例负责低速档的相对调速，上限防止直线速度提高后弯道速度同步过高。 */
#define LINE_CORNER_SPEED_PERCENT           50
#define LINE_CORNER_SPEED_MAX_RPM           30
#define LINE_SPEED_FULL_POSITION           800
#define LINE_SPEED_CORNER_POSITION        2500
#define LINE_BASE_ACCEL_RPM_PER_TICK          1  /* 出弯缓慢恢复 */
/* 进弯减速率随请求速度缩放：50RPM时3，100RPM时6 RPM/10ms。 */
#define LINE_BASE_DECEL_RPM_AT_REFERENCE      3
#define LINE_BASE_DECEL_REFERENCE_RPM        50
#define LINE_CORNER_RECOVERY_TICKS          30U  /* 深弯后保持弯道速度300ms */
/* 最终轮速目标只限制加速，减速/制动立即执行，避免重捕后单轮突然提速。 */
#define LINE_TRACKING_WHEEL_ACCEL_RPM_PER_TICK 2

#if LINE_CORNER_SPEED_PERCENT < 1 || LINE_CORNER_SPEED_PERCENT > 100
#error "LINE_CORNER_SPEED_PERCENT must be in range 1..100"
#endif

static int32_t average_count(const speed_service_state_t *speed)
{
    return (int32_t)(((int64_t)speed->left_count + speed->right_count) / 2);
}

/* 最终轮速整形：仅限制绝对值增大，减速与跨零回零立即执行，
 * 保证转弯内轮减速和制动能力不受平滑拖累。 */
int32_t line_tracking_service_limit_wheel_accel(int32_t current,
                                                int32_t target)
{
    if (current != 0 && target != 0 &&
        ((current < 0) != (target < 0))) {
        return 0;
    }

    int32_t current_abs = (current < 0) ? -current : current;
    int32_t target_abs = (target < 0) ? -target : target;
    if (target_abs <= current_abs) {
        return target;
    }

    int32_t next_abs = current_abs +
                       LINE_TRACKING_WHEEL_ACCEL_RPM_PER_TICK;
    if (next_abs > target_abs) {
        next_abs = target_abs;
    }
    return (target < 0) ? -next_abs : next_abs;
}

/** 按宏定义比例计算深弯/丢线时的基础速度，至少保留1 RPM。 */
static int32_t corner_base_target(int32_t requested_base)
{
    int32_t corner_base =
        (requested_base * LINE_CORNER_SPEED_PERCENT) / 100;
    if (corner_base > LINE_CORNER_SPEED_MAX_RPM) {
        corner_base = LINE_CORNER_SPEED_MAX_RPM;
    }
    return (corner_base < 1) ? 1 : corner_base;
}

/** 根据线偏差计算本周期期望基础速度，基础速度变化在调用方限速。 */
static int32_t tracking_base_target(int32_t requested_base,
                                    bool line_detected,
                                    int32_t position)
{
    int32_t corner_base = corner_base_target(requested_base);
    if (!line_detected) {
        return corner_base;
    }

    int32_t abs_position = (position < 0) ? -position : position;
    if (abs_position <= LINE_SPEED_FULL_POSITION) {
        return requested_base;
    }
    if (abs_position >= LINE_SPEED_CORNER_POSITION) {
        return corner_base;
    }

    int32_t span = LINE_SPEED_CORNER_POSITION - LINE_SPEED_FULL_POSITION;
    int32_t reduction = (requested_base - corner_base) *
                        (abs_position - LINE_SPEED_FULL_POSITION) / span;
    return requested_base - reduction;
}

/** 将基础速度向目标靠近：高速进弯更快减速，出弯仍缓慢恢复。 */
static int32_t approach_base(int32_t current,
                             int32_t target,
                             int32_t requested_base)
{
    if (current < target) {
        int32_t next = current + LINE_BASE_ACCEL_RPM_PER_TICK;
        return (next > target) ? target : next;
    }
    if (current > target) {
        int32_t decel_step =
            (requested_base * LINE_BASE_DECEL_RPM_AT_REFERENCE +
             LINE_BASE_DECEL_REFERENCE_RPM - 1) /
            LINE_BASE_DECEL_REFERENCE_RPM;
        if (decel_step < LINE_BASE_DECEL_RPM_AT_REFERENCE) {
            decel_step = LINE_BASE_DECEL_RPM_AT_REFERENCE;
        }
        int32_t next = current - decel_step;
        return (next < target) ? target : next;
    }
    return current;
}

/** 将本周期传感器、外环和距离状态原子覆盖到只读快照队列。 */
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
        g_state.requested_turn_rpm = line->requested_turn_rpm;
        g_state.reacquire_blending = line->reacquire_blending;
        /* stop_tracking已清零输出时，不允许局部line变量重新覆盖turn。 */
        if (g_state.active && g_state.output_valid) {
            g_state.turn_rpm = line->turn_rpm;
        }
        g_state.line_strength = line->line_strength;
        g_state.line_peak_strength = line->line_peak_strength;
        g_state.strong_channel_count = line->strong_channel_count;
        g_state.sensor_valid = line->sensor_valid;
        g_state.line_detected = line->line_detected;
    }

    g_state.target_counts = g_distance_control.target_counts;
    g_state.travelled_counts = g_distance_control.travelled;
    g_state.remaining_counts = g_distance_control.remaining;
    (void)xQueueOverwrite(g_state_queue, &g_state);
}

/**
 * 统一结束循线状态。正常到达/中止仅撤销输出；故障额外锁存ESTOP。
 * 普通(0,0)目标由app_tasks胶水层下发，避免service越过级联边界。
 */
static void stop_tracking(line_tracking_fault_t fault,
                          bool reached,
                          bool aborted)
{
    if (fault != LINE_TRACK_FAULT_NONE) {
        speed_service_emergency_stop();
    }
    if (!reached) {
        distance_control_abort(&g_distance_control);
    }
    line_tracking_control_reset(&g_line_control);
    g_state.active = false;
    g_state.reached = reached;
    g_state.aborted = aborted;
    g_state.fault = fault;
    g_requested_base_rpm = 0;
    g_state.base_rpm = 0;
    g_state.turn_rpm = 0;
    g_state.requested_turn_rpm = 0;
    g_state.reacquire_blending = false;
    g_state.output_valid = false;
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
    g_requested_base_rpm = 0;
    g_last_average_count = 0;
    g_no_progress_ticks = 0U;
    g_corner_recovery_ticks = 0U;
    g_line_was_lost = false;
    g_run_ticks = 0U;
    publish_state(NULL, NULL);
    return true;
}

bool line_tracking_service_start(int32_t target_counts,
                                 int32_t base_rpm)
{
    line_tracking_cmd_t command = {
        .type = LINE_TRACK_CMD_START,
        .target_counts = target_counts,
        .base_rpm = base_rpm,
    };

    if (g_command_queue == NULL || target_counts <= 0 || base_rpm <= 0 ||
        base_rpm > LINE_TRACKING_MAX_BASE_RPM) {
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

    /* 每周期默认无有效输出，禁止胶水层复用上一周期差速。 */
    g_state.turn_rpm = 0;
    g_state.output_valid = false;

    /* 先处理一次性START/ABORT命令，再计算本周期外环输出。 */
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
            /* 距离状态机只监督进度，不生成直行速度。 */
            distance_control_start_progress(
                &g_distance_control,
                command.target_counts,
                LINE_TRACKING_BRAKE_MARGIN_COUNTS,
                average_count(&speed));
            line_tracking_control_reset(&g_line_control);
            line_tracking_control_set_base_rpm(&g_line_control,
                                                command.base_rpm);
            g_last_average_count = average_count(&speed);
            g_no_progress_ticks = 0U;
            g_corner_recovery_ticks = 0U;
            g_line_was_lost = false;
            g_run_ticks = 0U;
            g_state.active = distance_control_is_active(&g_distance_control);
            g_state.reached = distance_control_is_reached(&g_distance_control);
            g_state.aborted = false;
            g_state.fault = LINE_TRACK_FAULT_NONE;
            g_requested_base_rpm = command.base_rpm;
            g_state.base_rpm = g_requested_base_rpm;
        }
    }

    if (g_state.active) {
        int32_t current_average = speed_ok ? average_count(&speed) : 0;
        if (!speed_ok) {
            stop_tracking(LINE_TRACK_FAULT_SPEED_STATE, false, false);
        } else if (++g_run_ticks > LINE_MAX_RUN_TICKS) {
            stop_tracking(LINE_TRACK_FAULT_PROGRESS, false, false);
        } else if (current_average == g_last_average_count &&
                   g_state.base_rpm != 0 &&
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
            /* 纯算法只产生turn_rpm；base_rpm保持为本次START参数。 */
            line_tracking_control_update(&g_line_control, &sensor, &line);
            if (line.stop_required) {
                stop_tracking(line.sensor_valid ? LINE_TRACK_FAULT_LOST :
                              LINE_TRACK_FAULT_CALIBRATION,
                              false, false);
            } else {
                /* 丢线期间暂停恢复计时；重新捕线后从头保持弯道速度，
                 * 避免边缘刚碰线便开始加速。深弯状态同样刷新保持时间。 */
                int32_t abs_position = (line.position < 0) ?
                                       -line.position : line.position;
                if (!line.line_detected) {
                    g_line_was_lost = true;
                    g_corner_recovery_ticks = LINE_CORNER_RECOVERY_TICKS;
                } else if (g_line_was_lost ||
                           abs_position >= LINE_SPEED_CORNER_POSITION) {
                    g_line_was_lost = false;
                    g_corner_recovery_ticks = LINE_CORNER_RECOVERY_TICKS;
                }
                int32_t target_base = tracking_base_target(
                    g_requested_base_rpm,
                    line.line_detected,
                    line.position);
                if (g_corner_recovery_ticks > 0U) {
                    target_base = corner_base_target(g_requested_base_rpm);
                    if (line.line_detected) {
                        g_corner_recovery_ticks--;
                    }
                }
                g_state.base_rpm = approach_base(g_state.base_rpm,
                                                  target_base,
                                                  g_requested_base_rpm);
                g_state.output_valid = true;
            }
        }

        if (g_state.active && speed_ok) {
            if (current_average != g_last_average_count) {
                g_no_progress_ticks = 0U;
            }
            g_last_average_count = current_average;
        }
    } else {
        /* 停止状态发布实时无滞回强度，便于安全地标定丢线阈值；
         * 不调用控制器 update，避免推进PID、丢线计数或搜索状态。 */
        line.sensor_valid = sensor.adc_ok &&
                            sensor.valid_mask == 0xFFU &&
                            GRAY_SENSOR_CALIBRATION_READY;
        if (line.sensor_valid) {
            for (uint8_t channel = 0U;
                 channel < GRAY_SENSOR_CHANNEL_COUNT;
                 channel++) {
                uint16_t strength = (uint16_t)(
                    GRAY_SENSOR_ADC_FULL_SCALE - sensor.normalized[channel]);
                line.line_strength += strength;
                if (strength > line.line_peak_strength) {
                    line.line_peak_strength = strength;
                }
                if (strength >= GRAY_SENSOR_LINE_STRONG_MIN) {
                    line.strong_channel_count++;
                }
            }
        }
        line.line_detected = line.sensor_valid &&
                             line.strong_channel_count > 0U &&
                             line.strong_channel_count <=
                                 GRAY_SENSOR_LINE_STRONG_CHANNEL_MAX;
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
