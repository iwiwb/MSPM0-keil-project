#include "FreeRTOS.h"
#include "task.h"
#include "ti_msp_dl_config.h"
#include "task/app_tasks.h"
#include "encoder/encoder.h"
#include "gray_sensor/gray_sensor.h"
#include "led/key.h"
#include "led/led.h"
#include "oled/oled.h"
#include "service/distance_service.h"
#include "service/line_tracking_service.h"
#include "service/speed_service.h"
#include "tb6612/tb6612.h"
#include "UART/uart0.h"
#include <limits.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#define TRACKING_DEBUG_PRINT_ENABLE       1
#define TRACKING_DEFAULT_BASE_RPM         20
#define TRACKING_DISTANCE_PRESET_COUNT    4U

static const int32_t g_tracking_distance_presets[
    TRACKING_DISTANCE_PRESET_COUNT] = {5000, 10000, 15000, 20000};

typedef enum {
    MOTION_MODE_IDLE = 0,
    MOTION_MODE_MANUAL,
    MOTION_MODE_STRAIGHT_DISTANCE,
    MOTION_MODE_LINE_TRACKING
} motion_mode_t;

static TaskHandle_t g_control_task_handle = NULL;
static TaskHandle_t g_speed_loop_task_handle = NULL;
static volatile motion_mode_t g_motion_mode = MOTION_MODE_IDLE;
static volatile uint8_t g_distance_preset_index = 0U;
static volatile uint32_t g_control_overruns = 0U;

static motion_mode_t motion_mode_get(void)
{
    motion_mode_t mode;
    taskENTER_CRITICAL();
    mode = g_motion_mode;
    taskEXIT_CRITICAL();
    return mode;
}

static void motion_mode_set(motion_mode_t mode)
{
    taskENTER_CRITICAL();
    g_motion_mode = mode;
    taskEXIT_CRITICAL();
}

static bool motion_try_claim(motion_mode_t mode)
{
    bool claimed = false;
    taskENTER_CRITICAL();
    if (g_motion_mode == MOTION_MODE_IDLE) {
        g_motion_mode = mode;
        claimed = true;
    }
    taskEXIT_CRITICAL();
    return claimed;
}

bool app_tasks_set_wheel_speed_target(int32_t left_rpm, int32_t right_rpm)
{
    bool accepted = false;
    motion_mode_t next_mode = (left_rpm == 0 && right_rpm == 0) ?
                              MOTION_MODE_IDLE : MOTION_MODE_MANUAL;

    taskENTER_CRITICAL();
    if (g_motion_mode == MOTION_MODE_IDLE ||
        g_motion_mode == MOTION_MODE_MANUAL) {
        g_motion_mode = next_mode;
        accepted = true;
    }
    taskEXIT_CRITICAL();
    if (!accepted) {
        return false;
    }

    if (next_mode == MOTION_MODE_MANUAL) {
        speed_service_clear_emergency_stop();
    }
    if (!speed_service_set_target(left_rpm, right_rpm)) {
        motion_mode_set(MOTION_MODE_IDLE);
        return false;
    }
    return true;
}

bool app_tasks_get_wheel_speed(app_wheel_speed_t *out)
{
    speed_service_state_t state;
    if (out == NULL || !speed_service_get_state(&state)) {
        return false;
    }
    out->left_rpm = state.left_rpm;
    out->right_rpm = state.right_rpm;
    out->left_target_rpm = state.left_target_rpm;
    out->right_target_rpm = state.right_target_rpm;
    out->stopped = state.stopped;
    return true;
}

bool app_tasks_drive_distance(int32_t target_counts, int32_t cruise_rpm,
                              int32_t brake_margin)
{
    if (!motion_try_claim(MOTION_MODE_STRAIGHT_DISTANCE)) {
        return false;
    }
    speed_service_clear_emergency_stop();
    if (!distance_service_start(target_counts, cruise_rpm, brake_margin)) {
        motion_mode_set(MOTION_MODE_IDLE);
        return false;
    }
    return true;
}

bool app_tasks_abort_distance(void)
{
    if (motion_mode_get() != MOTION_MODE_STRAIGHT_DISTANCE) {
        return false;
    }
    return distance_service_abort();
}

bool app_tasks_get_distance_status(app_distance_status_t *out)
{
    distance_service_state_t state;
    if (out == NULL || !distance_service_get_state(&state)) {
        return false;
    }
    out->target_counts = state.target_counts;
    out->travelled_counts = state.travelled_counts;
    out->remaining_counts = state.remaining_counts;
    out->cruise_rpm = state.cruise_rpm;
    out->active = state.active;
    out->reached = state.reached;
    out->fault = state.fault;
    return true;
}

bool app_tasks_start_line_tracking(int32_t target_counts,
                                   int32_t base_rpm)
{
    bool started = false;

    /*
     * 对外只暴露“距离 + 基础速度”。制动余量属于循线service内部策略，
     * 外部调用者不需要知道距离状态机的实现细节。
     *
     * 暂停任务调度，把“占用模式→投递START→清ESTOP”作为一个不可被
     * control_task插入的事务；硬件中断仍可响应，且队列操作不阻塞。
     */
    vTaskSuspendAll();
    if (motion_try_claim(MOTION_MODE_LINE_TRACKING)) {
        if (line_tracking_service_start(target_counts, base_rpm)) {
            /* 新的显式START命令允许解除上一次故障留下的ESTOP锁存。 */
            speed_service_clear_emergency_stop();
            started = true;
        } else {
            motion_mode_set(MOTION_MODE_IDLE);
        }
    }
    (void)xTaskResumeAll();
    return started;
}

bool app_tasks_abort_line_tracking(void)
{
    if (motion_mode_get() != MOTION_MODE_LINE_TRACKING) {
        return false;
    }
    return line_tracking_service_abort();
}

bool app_tasks_get_line_tracking_status(app_line_tracking_status_t *out)
{
    if (out == NULL || !line_tracking_service_get_state(&out->control)) {
        return false;
    }
    taskENTER_CRITICAL();
    out->selected_distance_index = g_distance_preset_index;
    out->selected_distance_counts =
        g_tracking_distance_presets[g_distance_preset_index];
    out->control_overruns = g_control_overruns;
    taskEXIT_CRITICAL();
    return true;
}

static void led_task(void *pvParameters)
{
    (void)pvParameters;
    for (;;) {
        led_toggle();
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

static void handle_control_keys(void)
{
    static bool user_key_was = false;
    static bool distance_key_was = false;
    bool user_key_now = key_read_user();
    bool distance_key_now = key_read_distance_select();
    bool user_pressed = user_key_now && !user_key_was;
    bool distance_pressed = distance_key_now && !distance_key_was;
    motion_mode_t mode = motion_mode_get();

    user_key_was = user_key_now;
    distance_key_was = distance_key_now;

    if (distance_pressed && mode == MOTION_MODE_IDLE) {
        g_distance_preset_index++;
        if (g_distance_preset_index >= TRACKING_DISTANCE_PRESET_COUNT) {
            g_distance_preset_index = 0U;
        }
    }

    if (!user_pressed) {
        return;
    }

    if (mode == MOTION_MODE_LINE_TRACKING) {
        (void)app_tasks_abort_line_tracking();
    } else if (mode == MOTION_MODE_STRAIGHT_DISTANCE) {
        (void)app_tasks_abort_distance();
    } else if (mode == MOTION_MODE_MANUAL) {
        (void)speed_service_set_target(0, 0);
        motion_mode_set(MOTION_MODE_IDLE);
    } else {
        int32_t target = g_tracking_distance_presets[g_distance_preset_index];
        /* PB21只调用公开API，不直接操作循线service或速度目标。 */
        (void)app_tasks_start_line_tracking(target,
                                            TRACKING_DEFAULT_BASE_RPM);
    }
}

/** 将64位中间结果安全收敛到速度服务使用的int32_t范围。 */
static int32_t clamp_i64_to_i32(int64_t value)
{
    if (value > INT32_MAX) {
        return INT32_MAX;
    }
    if (value < INT32_MIN) {
        return INT32_MIN;
    }
    return (int32_t)value;
}

/**
 * @brief 将循线外环的“基础速度 + 差速修正”合成为两轮速度目标。
 *
 * 该边界参考角度闭环串速度闭环：line_tracking_control只计算turn，
 * line_tracking_service只发布base/turn，task胶水层负责base±turn并下发
 * speed_service，避免循线算法直接依赖两轮速度内环。
 */
static bool apply_line_tracking_target(
    const line_tracking_service_state_t *state)
{
    if (state == NULL || !state->active || !state->output_valid ||
        state->fault != LINE_TRACK_FAULT_NONE) {
        return false;
    }

    int32_t left_rpm = clamp_i64_to_i32(
        (int64_t)state->base_rpm - state->turn_rpm);
    int32_t right_rpm = clamp_i64_to_i32(
        (int64_t)state->base_rpm + state->turn_rpm);
    return speed_service_set_target(left_rpm, right_rpm);
}

/*
 * 统一上层10ms任务：定时器只通知本任务；本任务更新灰度/循迹/定距目标后，
 * 再通知速度环。同一节拍严格保证“上层目标先更新，速度内环后执行”。
 */
static void control_task(void *pvParameters)
{
    (void)pvParameters;

    NVIC_SetPriority(TIMER_0_INST_INT_IRQN, 3);
    NVIC_ClearPendingIRQ(TIMER_0_INST_INT_IRQN);
    NVIC_EnableIRQ(TIMER_0_INST_INT_IRQN);
    DL_TimerG_startCounter(TIMER_0_INST);

    for (;;) {
        uint32_t notify_count = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (notify_count > 1U) {
            motion_mode_t fault_mode = motion_mode_get();
            g_control_overruns += notify_count - 1U;
            speed_service_emergency_stop();
            if (fault_mode == MOTION_MODE_LINE_TRACKING) {
                (void)line_tracking_service_abort();
                line_tracking_service_step_10ms();
            } else if (fault_mode == MOTION_MODE_STRAIGHT_DISTANCE) {
                (void)distance_service_abort();
                distance_service_step_10ms();
            }
            motion_mode_set(MOTION_MODE_IDLE);
            if (g_speed_loop_task_handle != NULL) {
                xTaskNotifyGive(g_speed_loop_task_handle);
            }
            continue;
        }

        if (speed_service_is_emergency_stopped()) {
            motion_mode_t stopped_mode = motion_mode_get();
            if (stopped_mode == MOTION_MODE_LINE_TRACKING) {
                (void)line_tracking_service_abort();
            } else if (stopped_mode == MOTION_MODE_STRAIGHT_DISTANCE) {
                (void)distance_service_abort();
                distance_service_step_10ms();
            }
            motion_mode_set(MOTION_MODE_IDLE);
        }

        handle_control_keys();
        motion_mode_t mode = motion_mode_get();

        /* 停止状态也扫描并发布灰度预览，但不会覆盖其他模式速度目标。 */
        line_tracking_service_step_10ms();

        if (mode == MOTION_MODE_LINE_TRACKING) {
            line_tracking_service_state_t tracking;
            if (!line_tracking_service_get_state(&tracking)) {
                /* 状态队列异常时不能沿用上一周期轮速。 */
                speed_service_emergency_stop();
                (void)line_tracking_service_abort();
                motion_mode_set(MOTION_MODE_IDLE);
            } else if (!tracking.active) {
                /* 正常到达、用户中止或service故障都统一在胶水层归零。 */
                (void)speed_service_set_target(0, 0);
                motion_mode_set(MOTION_MODE_IDLE);
            } else if (!apply_line_tracking_target(&tracking)) {
                /* 活动状态却没有有效base/turn，按控制链故障锁存制动。 */
                speed_service_emergency_stop();
                (void)line_tracking_service_abort();
                motion_mode_set(MOTION_MODE_IDLE);
            }
        } else if (mode == MOTION_MODE_STRAIGHT_DISTANCE) {
            distance_service_step_10ms();
            if (!distance_service_is_active_snapshot()) {
                motion_mode_set(MOTION_MODE_IDLE);
            }
        }

        /* 即使 ADC/循迹故障也必须走到这里，让速度环执行停车目标。 */
        if (g_speed_loop_task_handle != NULL) {
            xTaskNotifyGive(g_speed_loop_task_handle);
        }
    }
}

static void speed_loop_task(void *pvParameters)
{
    (void)pvParameters;
    for (;;) {
        uint32_t notify_count =
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(30));
        if (notify_count != 1U) {
            speed_service_emergency_stop();
            continue;
        }
        speed_service_step_10ms();
    }
}

static const char *fault_name(line_tracking_fault_t fault)
{
    switch (fault) {
    case LINE_TRACK_FAULT_NONE:        return "OK";
    case LINE_TRACK_FAULT_ADC:         return "ADC";
    case LINE_TRACK_FAULT_CALIBRATION: return "CAL";
    case LINE_TRACK_FAULT_LOST:        return "LOST";
    case LINE_TRACK_FAULT_SPEED_STATE: return "SPD";
    case LINE_TRACK_FAULT_PROGRESS:    return "MOVE";
    default:                           return "UNK";
    }
}

static void oled_task(void *pvParameters)
{
    (void)pvParameters;
    app_line_tracking_status_t status;
    app_wheel_speed_t wheel;

    OLED_Init();
    OLED_Clear();
    OLED_vsprint(0, 0, 16, "Gray Track Init");
    OLED_Refresh();

    for (;;) {
        OLED_Clear();
        if (!app_tasks_get_line_tracking_status(&status)) {
            OLED_vsprint(0, 0, 16, "wait service");
        } else {
            bool wheel_ok = app_tasks_get_wheel_speed(&wheel);
            OLED_vsprint(0, 0, 16, "D:%ld R:%ld",
                         (long)status.selected_distance_counts,
                         (long)status.control.remaining_counts);
            OLED_vsprint(0, 16, 16, "E:%ld T:%ld",
                         (long)status.control.line_position,
                         (long)status.control.turn_rpm);
            /* 左右目标来自task胶水层合成后的速度服务快照。 */
            OLED_vsprint(0, 32, 16, "L:%ld R:%ld",
                         wheel_ok ? (long)wheel.left_target_rpm : 0L,
                         wheel_ok ? (long)wheel.right_target_rpm : 0L);
            OLED_vsprint(0, 48, 16, "%s %s O:%lu",
                         status.control.active ? "TRACK" :
                         (status.control.reached ? "DONE" : "STOP"),
                         fault_name(status.control.fault),
                         (unsigned long)status.control_overruns);
        }
        OLED_Refresh();
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

#if TRACKING_DEBUG_PRINT_ENABLE
static void debug_task(void *pvParameters)
{
    (void)pvParameters;
    app_line_tracking_status_t status;
    app_wheel_speed_t wheel;
    char buffer[224];
    uint32_t sequence = 0U;

    for (;;) {
        if (app_tasks_get_line_tracking_status(&status) &&
            app_tasks_get_wheel_speed(&wheel)) {
            snprintf(buffer, sizeof(buffer),
                     "TEL seq=%lu t=%lu en=%u valid=%u line=%u pos=%ld base=%ld turn=%ld l=%ld r=%ld travel=%ld remain=%ld fault=%u ov=%lu\r\n",
                     (unsigned long)sequence++,
                     (unsigned long)xTaskGetTickCount(),
                     status.control.active ? 1U : 0U,
                     status.control.output_valid ? 1U : 0U,
                     status.control.line_detected ? 1U : 0U,
                     (long)status.control.line_position,
                     (long)status.control.base_rpm,
                     (long)status.control.turn_rpm,
                     (long)wheel.left_target_rpm,
                     (long)wheel.right_target_rpm,
                     (long)status.control.travelled_counts,
                     (long)status.control.remaining_counts,
                     (unsigned int)status.control.fault,
                     (unsigned long)status.control_overruns);
            uart0_sendStr(buffer);
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
#endif

void app_tasks_start(void)
{
    if (!speed_service_init() ||
        !distance_service_init() ||
        !line_tracking_service_init()) {
        tb6612_brake();
        while (1) {}
    }

    BaseType_t create_ok = pdPASS;
    if (xTaskCreate(control_task, "GRAY_CTRL", 768, NULL, 3,
                    &g_control_task_handle) != pdPASS) {
        create_ok = pdFAIL;
    }
    if (xTaskCreate(speed_loop_task, "SPD_LOOP", 512, NULL, 4,
                    &g_speed_loop_task_handle) != pdPASS) {
        create_ok = pdFAIL;
    }
    if (xTaskCreate(oled_task, "OLED", 512, NULL, 1, NULL) != pdPASS) {
        create_ok = pdFAIL;
    }
#if TRACKING_DEBUG_PRINT_ENABLE
    if (xTaskCreate(debug_task, "TRACK_DBG", 512, NULL, 1, NULL) != pdPASS) {
        create_ok = pdFAIL;
    }
#endif
    if (xTaskCreate(led_task, "LED", 128, NULL, 1, NULL) != pdPASS) {
        create_ok = pdFAIL;
    }
    if (create_ok != pdPASS) {
        speed_service_emergency_stop();
        while (1) {}
    }

    vTaskStartScheduler();
    tb6612_brake();
    while (1) {}
}

void GROUP1_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    if (encoder_right_int_is_pending()) {
        encoder_right_irq_handler();
    }
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void TIMER_0_INST_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    if (DL_TimerG_getPendingInterrupt(TIMER_0_INST) == DL_TIMER_IIDX_ZERO &&
        g_control_task_handle != NULL) {
        vTaskNotifyGiveFromISR(g_control_task_handle,
                               &xHigherPriorityTaskWoken);
    }
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    tb6612_brake();
    while (1) {}
}

void vApplicationGetIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer,
    StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize)
{
    static StaticTask_t xIdleTaskTCB;
    static StackType_t uxIdleTaskStack[configMINIMAL_STACK_SIZE];
    *ppxIdleTaskTCBBuffer = &xIdleTaskTCB;
    *ppxIdleTaskStackBuffer = uxIdleTaskStack;
    *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
}

void vApplicationGetTimerTaskMemory(StaticTask_t **ppxTimerTaskTCBBuffer,
    StackType_t **ppxTimerTaskStackBuffer, uint32_t *pulTimerTaskStackSize)
{
    static StaticTask_t xTimerTaskTCB;
    static StackType_t uxIdleTaskStack[configTIMER_TASK_STACK_DEPTH];
    *ppxTimerTaskTCBBuffer = &xTimerTaskTCB;
    *ppxTimerTaskStackBuffer = uxIdleTaskStack;
    *pulTimerTaskStackSize = configTIMER_TASK_STACK_DEPTH;
}
