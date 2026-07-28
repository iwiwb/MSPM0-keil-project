/* ============================================================================
 *   闲鱼定制 小研分享屋
 *   任何非闲鱼小研分享屋出售的均为盗版
 *   正式比赛代码绑定机器绑定芯片，任何二手出售均无效
 *   请认准正版
 * ============================================================================ */

/**
 * @file app_tasks.c
 * @brief FreeRTOS任务、ISR分发和应用接口。
 *
 * 控制链：TIMG12 -> TRACK -> SPD_LOOP。
 * TRACK只执行循迹service并通知SPD_LOOP；SPD_LOOP只执行速度service。
 */
#include "FreeRTOS.h"
#include "task.h"
#include "ti_msp_dl_config.h"
#include "task/app_tasks.h"
#include "control/line_tracking_config.h"
#include "encoder/encoder.h"
#include "led/key.h"
#include "led/led.h"
#include "oled/oled.h"
#include "service/line_tracking_service.h"
#include "service/speed_service.h"
#include "tb6612/tb6612.h"
#include "UART/uart0.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>


#define LINE_TRACKING_DEFAULT_BASE_RPM         50  /* PB21默认速度；0=禁用启动 */

/* 调试遥测默认关闭，避免串口输出影响10ms控制节拍。 */
#define TRACKING_DEBUG_PRINT_ENABLE 0

/* PA18循环选择的编码器距离档位，单位不是毫米或厘米。 */
static const int32_t g_tracking_distance_presets[] = {
    50000, 100000, 150000, 200000
};
#define TRACKING_PRESET_COUNT \
    (sizeof(g_tracking_distance_presets) / sizeof(g_tracking_distance_presets[0]))

/* TIMG12通知TRACK，TRACK完成外环后再通知SPD_LOOP。 */
static TaskHandle_t g_tracking_task_handle = NULL;
static TaskHandle_t g_speed_loop_task_handle = NULL;

/* KEY任务写、OLED任务读，读取时使用临界区保护。 */
static volatile uint8_t g_distance_preset_index = 0U;

bool app_tasks_set_wheel_speed_target(int32_t left_rpm, int32_t right_rpm)
{
    /* 循迹运行期间由line_tracking_service独占轮速目标写入权。 */
    if (line_tracking_service_is_active_snapshot()) {
        return false;
    }
    return speed_service_set_target(left_rpm, right_rpm);
}

bool app_tasks_start_line_tracking(int32_t target_counts, int32_t base_rpm)
{
    return line_tracking_service_start(target_counts, base_rpm);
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

bool app_tasks_get_line_tracking_status(app_line_tracking_status_t *out)
{
    line_tracking_service_state_t state;
    if (out == NULL || !line_tracking_service_get_state(&state)) {
        return false;
    }

    out->target_counts = state.target_counts;
    out->travelled_counts = state.travelled_counts;
    out->remaining_counts = state.remaining_counts;
    out->line_position = state.line_position;
    out->steering_error = state.steering_error;
    out->base_rpm = state.base_rpm;
    out->turn_rpm = state.turn_rpm;
    out->line_peak_strength = state.line_peak_strength;
    out->strong_channel_count = state.strong_channel_count;
    out->digital_mask = state.digital_mask;
    out->active = state.active;
    out->reached = state.reached;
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

/** PA18选择距离；PB21只在停止状态启动，运行期间按键不停车。 */
static void key_task(void *pvParameters)
{
    (void)pvParameters;
    bool user_key_was = false;
    bool distance_key_was = false;

    for (;;) {
        bool user_key_now = key_read_user();
        bool distance_key_now = key_read_distance_select();
        bool user_pressed = user_key_now && !user_key_was;
        bool distance_pressed = distance_key_now && !distance_key_was;
        user_key_was = user_key_now;
        distance_key_was = distance_key_now;

        if (distance_pressed) {
            g_distance_preset_index =
                (uint8_t)((g_distance_preset_index + 1U) %
                          TRACKING_PRESET_COUNT);
        }

        if (user_pressed &&
            !line_tracking_service_is_active_snapshot()) {
            int32_t target =
                g_tracking_distance_presets[g_distance_preset_index];
            (void)app_tasks_start_line_tracking(
                target, LINE_TRACKING_DEFAULT_BASE_RPM);
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/** 外环任务：等待10ms节拍，更新轮速目标，再通知独立速度环。 */
static void tracking_task(void *pvParameters)
{
    (void)pvParameters;

    NVIC_SetPriority(TIMER_0_INST_INT_IRQN, 3);
    NVIC_ClearPendingIRQ(TIMER_0_INST_INT_IRQN);
    NVIC_EnableIRQ(TIMER_0_INST_INT_IRQN);
    DL_TimerG_startCounter(TIMER_0_INST);

    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        line_tracking_service_step_10ms();
        xTaskNotifyGive(g_speed_loop_task_handle);
    }
}

/** 内环任务：只执行编码器采样、速度PID和PWM输出。 */
static void speed_loop_task(void *pvParameters)
{
    (void)pvParameters;
    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        speed_service_step_10ms();
    }
}

/** 200ms刷新一次状态，只读快照，不参与任何控制计算。 */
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
            taskENTER_CRITICAL();
            int32_t selected =
                g_tracking_distance_presets[g_distance_preset_index];
            taskEXIT_CRITICAL();

            OLED_vsprint(0, 0, 16, "S:%ld R:%ld",
                         (long)selected,
                         (long)status.remaining_counts);
            OLED_vsprint(0, 16, 16, "P:%ld T:%ld",
                         (long)status.line_position,
                         (long)status.turn_rpm);
            OLED_vsprint(0, 32, 16, "L:%ld R:%ld",
                         wheel_ok ? (long)wheel.left_target_rpm : 0L,
                         wheel_ok ? (long)wheel.right_target_rpm : 0L);
            OLED_vsprint(0, 48, 16, "%s",
                         status.active ? "TRACK" :
                         (status.reached ? "DONE" : "STOP"));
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
    char buffer[192];
    uint32_t sequence = 0U;

    for (;;) {
        if (app_tasks_get_line_tracking_status(&status) &&
            app_tasks_get_wheel_speed(&wheel)) {
            snprintf(buffer, sizeof(buffer),
                     "TEL seq=%lu t=%lu en=%u mask=%u peak=%u strong=%u pos=%ld err=%ld base=%ld turn=%ld l=%ld r=%ld lm=%ld rm=%ld travel=%ld remain=%ld\r\n",
                     (unsigned long)sequence++,
                     (unsigned long)xTaskGetTickCount(),
                     status.active ? 1U : 0U,
                     (unsigned int)status.digital_mask,
                     (unsigned int)status.line_peak_strength,
                     (unsigned int)status.strong_channel_count,
                     (long)status.line_position,
                     (long)status.steering_error,
                     (long)status.base_rpm,
                     (long)status.turn_rpm,
                     (long)wheel.left_target_rpm,
                     (long)wheel.right_target_rpm,
                     (long)wheel.left_rpm,
                     (long)wheel.right_rpm,
                     (long)status.travelled_counts,
                     (long)status.remaining_counts);
            uart0_sendStr(buffer);
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
#endif

void app_tasks_start(void)
{
    /* 服务和任务必须全部创建成功，之后TRACK才会启动硬件节拍。 */
    if (!speed_service_init() || !line_tracking_service_init()) {
        tb6612_brake();
        while (1) {}
    }

    BaseType_t create_ok = pdPASS;

    /* 速度环优先级4高于外环3，收到通知后立即消费最新轮速目标。 */
    if (xTaskCreate(tracking_task, "TRACK", 768, NULL, 3,
                    &g_tracking_task_handle) != pdPASS) {
        create_ok = pdFAIL;
    }
    if (xTaskCreate(speed_loop_task, "SPD_LOOP", 512, NULL, 4,
                    &g_speed_loop_task_handle) != pdPASS) {
        create_ok = pdFAIL;
    }
    if (xTaskCreate(key_task, "KEY", 192, NULL, 2, NULL) != pdPASS) {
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
        tb6612_brake();
        while (1) {}
    }

    vTaskStartScheduler();
    tb6612_brake();
    while (1) {}
}

/** 右编码器GPIO双边沿中断，仅更新软件正交计数。 */
void GROUP1_IRQHandler(void)
{
    if (encoder_right_int_is_pending()) {
        encoder_right_irq_handler();
    }
}

/** TIMG12每10ms只通知TRACK，不在中断中采样灰度或计算PID。 */
void TIMER_0_INST_IRQHandler(void)
{
    BaseType_t higher_priority_task_woken = pdFALSE;
    if (DL_TimerG_getPendingInterrupt(TIMER_0_INST) == DL_TIMER_IIDX_ZERO &&
        g_tracking_task_handle != NULL) {
        vTaskNotifyGiveFromISR(g_tracking_task_handle,
                               &higher_priority_task_woken);
    }
    portYIELD_FROM_ISR(higher_priority_task_woken);
}

/** RTOS栈溢出属于系统致命错误，直接硬件制动并停机。 */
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
    static StaticTask_t idle_task_tcb;
    static StackType_t idle_task_stack[configMINIMAL_STACK_SIZE];
    *ppxIdleTaskTCBBuffer = &idle_task_tcb;
    *ppxIdleTaskStackBuffer = idle_task_stack;
    *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
}

void vApplicationGetTimerTaskMemory(StaticTask_t **ppxTimerTaskTCBBuffer,
    StackType_t **ppxTimerTaskStackBuffer, uint32_t *pulTimerTaskStackSize)
{
    static StaticTask_t timer_task_tcb;
    static StackType_t timer_task_stack[configTIMER_TASK_STACK_DEPTH];
    *ppxTimerTaskTCBBuffer = &timer_task_tcb;
    *ppxTimerTaskStackBuffer = timer_task_stack;
    *pulTimerTaskStackSize = configTIMER_TASK_STACK_DEPTH;
}
