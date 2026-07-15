/**
 * @file    app_tasks.c
 * @brief   speed-only + 距离控制: FreeRTOS 任务入口、ISR 分发与应用层 API
 *
 * @details 已移除角度环 (yaw_loop_service / yaw_control / attitude_service
 *          / MPU6050)。控制链路：
 *            TIMER_0 (10ms) → speed_loop_task → speed_service → tb6612
 *
 *          距离控制为速度环上层监督（distance_task，10ms）：
 *            - 读速度环状态快照中的左右轮累计计数，取平均；
 *            - 交 distance_control 纯算法决定左右轮目标 RPM；
 *            - 下发 speed_service_set_target()，到点 (0,0) 由速度环制动。
 *
 *          PB21 按键：空闲/到达时启动一次预设距离行驶；行驶中按下则中止。
 *          OLED 显示距离控制状态（行驶中/已到达）或速度快照（空闲时）。
 */

#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include "ti_msp_dl_config.h"
#include "task/app_tasks.h"
#include "led/led.h"
#include "led/key.h"
#include "oled/oled.h"
#include "encoder/encoder.h"
#include "service/speed_service.h"
#include "control/distance_control.h"
#include "common/util.h"
#include "UART/uart0.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>

/* ═══════════════════════════════════════════════════════════════════════════
 *  编译开关
 * ═══════════════════════════════════════════════════════════════════════════ */
/** @brief 启用串口 DEBUG 任务：行驶时输出 travelled,remaining CSV，便于标定 */
#define SPEED_DEBUG_PRINT_ENABLE  1

/* ═══════════════════════════════════════════════════════════════════════════
 *  距离控制预设参数（按键启动用；可按实测标定调整）
 * ═══════════════════════════════════════════════════════════════════════════ */
/** 预设目标脉冲数：13200 = 输出轴 1 圈（440 脉冲/圈 × 30 减速比）。 */
#define DEFAULT_DRIVE_COUNTS      5000
/** 预设巡航速度 RPM（正=前进）。 */
#define DEFAULT_CRUISE_RPM        20
/** 制动余量脉冲：到 (target - brake_margin) 时下发 (0,0)。
 *  补偿匀速急停的惯性过冲，需实测标定。0 = 到点即停（最大过冲）。 */
#define DEFAULT_BRAKE_MARGIN      1500

/* ═══════════════════════════════════════════════════════════════════════════
 *  任务句柄与全局状态
 * ═══════════════════════════════════════════════════════════════════════════ */
static TaskHandle_t   g_speed_loop_task_handle = NULL;
static TaskHandle_t   g_distance_task_handle   = NULL;
static QueueHandle_t  g_distance_cmd_queue     = NULL;  /* 长度 1，覆盖写 */
static distance_control_t g_distance_ctrl;              /* 距离控制纯算法状态 */

/** 距离控制命令消息（入队/出队统一类型）。 */
typedef struct {
    int32_t target_counts;
    int32_t cruise_rpm;
    int32_t brake_margin;
} dist_cmd_t;

/* ═══════════════════════════════════════════════════════════════════════════
 *  对外 API
 * ═══════════════════════════════════════════════════════════════════════════ */

bool app_tasks_set_wheel_speed_target(int32_t left_rpm, int32_t right_rpm)
{
    /* 距离控制行驶期间拒绝外部速度目标，避免冲突。 */
    if (distance_control_is_active(&g_distance_ctrl)) {
        return false;
    }
    return speed_service_set_target(left_rpm, right_rpm);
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

bool app_tasks_drive_distance(int32_t target_counts, int32_t cruise_rpm)
{
    if (g_distance_cmd_queue == NULL) {
        return false;
    }
    dist_cmd_t cmd = {
        .target_counts = target_counts,
        .cruise_rpm    = cruise_rpm,
        .brake_margin  = DEFAULT_BRAKE_MARGIN,
    };
    return (xQueueOverwrite(g_distance_cmd_queue, &cmd) == pdPASS);
}

bool app_tasks_abort_distance(void)
{
    distance_control_abort(&g_distance_ctrl);
    return speed_service_set_target(0, 0);
}

bool app_tasks_get_distance_status(app_distance_status_t *out)
{
    if (out == NULL) {
        return false;
    }
    out->target_counts    = g_distance_ctrl.target_counts;
    out->travelled_counts = g_distance_ctrl.travelled;
    out->remaining_counts = g_distance_ctrl.remaining;
    out->cruise_rpm       = g_distance_ctrl.cruise_rpm;
    out->active           = distance_control_is_active(&g_distance_ctrl);
    out->reached          = distance_control_is_reached(&g_distance_ctrl);
    return true;
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  FreeRTOS 任务入口
 * ═══════════════════════════════════════════════════════════════════════════ */

/* LED 心跳任务 */
static void led_task(void *pvParameters)
{
    (void)pvParameters;
    for (;;) {
        led_toggle();
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

/* 速度环任务：TIMER_0 10ms 驱动，speed_service 内部 5 分频。 */
static void speed_loop_task(void *pvParameters)
{
    (void)pvParameters;

    NVIC_SetPriority(TIMER_0_INST_INT_IRQN, 3);
    NVIC_ClearPendingIRQ(TIMER_0_INST_INT_IRQN);
    NVIC_EnableIRQ(TIMER_0_INST_INT_IRQN);
    DL_TimerG_startCounter(TIMER_0_INST);

    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        speed_service_step_10ms();
    }
}

/* 距离控制任务：10ms 监督，速度环上层。
 * 优先级 4 高于 speed_loop (3)：到点时下发的 (0,0) 能及时被速度环接收。
 * 不直接访问编码器/TB6612，只读速度环状态快照 + 下发速度目标。 */
static void distance_task(void *pvParameters)
{
    (void)pvParameters;

    for (;;) {
        /* 取最新命令（非阻塞）。 */
        dist_cmd_t cmd;
        if (g_distance_cmd_queue != NULL &&
            xQueueReceive(g_distance_cmd_queue, &cmd, 0) == pdPASS) {
            speed_service_state_t ss;
            if (speed_service_get_state(&ss)) {
                int32_t avg = (ss.left_count + ss.right_count) / 2;
                distance_control_start(&g_distance_ctrl,
                                       cmd.target_counts,
                                       cmd.cruise_rpm,
                                       cmd.brake_margin,
                                       avg);
            }
        }

        if (!distance_control_is_active(&g_distance_ctrl)) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        /* 10ms 监督：读平均累计计数，交纯算法决定左右轮目标。 */
        speed_service_state_t ss;
        if (speed_service_get_state(&ss)) {
            int32_t avg = (ss.left_count + ss.right_count) / 2;
            int32_t left_rpm = 0;
            int32_t right_rpm = 0;
            (void)distance_control_update(&g_distance_ctrl, avg,
                                          &left_rpm, &right_rpm);
            (void)speed_service_set_target(left_rpm, right_rpm);
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/* PB21 按键任务：
 *   - 空闲/已到达：按下启动一次预设距离行驶。
 *   - 行驶中：按下紧急中止并制动。 */
static void distance_key_task(void *pvParameters)
{
    (void)pvParameters;
    bool key_was = false;

    for (;;) {
        bool key_now = key_read_user();

        if (key_now && !key_was) {
            if (distance_control_is_active(&g_distance_ctrl)) {
                (void)app_tasks_abort_distance();
            } else {
                (void)app_tasks_drive_distance(DEFAULT_DRIVE_COUNTS,
                                               DEFAULT_CRUISE_RPM);
            }
        }

        key_was = key_now;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/* OLED 显示：
 *   - 行驶中/已到达：显示距离状态（目标/已行驶/剩余/巡航速度）。
 *   - 空闲：显示速度快照 + READY 提示。 */
static void oled_task(void *pvParameters)
{
    (void)pvParameters;
    app_distance_status_t ds;
    app_wheel_speed_t ws;
    uint16_t clear_count = 99;

    OLED_Init();
    OLED_Clear();
    OLED_vsprint(0, 0, 16, "Dist-Ctrl Init");
    OLED_Refresh();

    for (;;) {
        bool ds_ok = app_tasks_get_distance_status(&ds);

        clear_count++;
        if (clear_count >= 100) {
            OLED_Clear();
            clear_count = 0;
        }

        if (ds_ok && (ds.active || ds.reached)) {
            const char *tag = ds.active ? "RUN" : "DONE";
            OLED_vsprint(0, 0,  16, "DIST:%s %ld",
                         tag, (long)ds.target_counts);
            OLED_vsprint(0, 16, 16, "got:%ld left:%ld",
                         (long)ds.travelled_counts,
                         (long)ds.remaining_counts);
            OLED_vsprint(0, 32, 16, "RPM:%ld",
                         (long)ds.cruise_rpm);
            if (ds.reached && !ds.active) {
                OLED_vsprint(0, 48, 16, "REACHED");
            } else {
                (void)app_tasks_get_wheel_speed(&ws);
                OLED_vsprint(0, 48, 16, "%s",
                             ws.stopped ? "BRAKE" : "DRIVE");
            }
        } else {
            (void)app_tasks_get_wheel_speed(&ws);
            int32_t la = util_abs_i32(ws.left_rpm);
            int32_t ra = util_abs_i32(ws.right_rpm);
            char ls = (ws.left_rpm < 0) ? '-' : ' ';
            char rs = (ws.right_rpm < 0) ? '-' : ' ';

            OLED_vsprint(0, 0,  16, "READY press KEY");
            OLED_vsprint(0, 16, 16, "L:%c%3ld R:%c%3ld",
                         ls, (long)la, rs, (long)ra);
            OLED_vsprint(0, 32, 16, "TGT:%ld cnts",
                         (long)DEFAULT_DRIVE_COUNTS);
            OLED_vsprint(0, 48, 16, "%s", ws.stopped ? "STOP" : "RUN ");
        }

        OLED_Refresh();
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

/* 串口 DEBUG 任务：行驶时输出 travelled,remaining CSV，便于标定 brake_margin。
 *  空闲时输出左右轮 RPM。设 SPEED_DEBUG_PRINT_ENABLE=0 可关闭。 */
#if SPEED_DEBUG_PRINT_ENABLE
static void debug_print(void *pvParameters)
{
    (void)pvParameters;
    app_distance_status_t ds;
    app_wheel_speed_t ws;
    char buf[128];

    for (;;) {
        if (app_tasks_get_distance_status(&ds) && (ds.active || ds.reached)) {
            snprintf(buf, sizeof(buf), "D,%ld,%ld\r\n",
                     (long)ds.travelled_counts, (long)ds.remaining_counts);
            uart0_sendStr(buf);
        } else if (app_tasks_get_wheel_speed(&ws)) {
            snprintf(buf, sizeof(buf), "S,%ld,%ld\r\n",
                     (long)ws.left_rpm, (long)ws.right_rpm);
            uart0_sendStr(buf);
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
#endif

/* ═══════════════════════════════════════════════════════════════════════════
 *  任务创建与启动
 * ═══════════════════════════════════════════════════════════════════════════ */
void app_tasks_start(void)
{
    if (!speed_service_init()) {
        while (1) {}
    }

    distance_control_init(&g_distance_ctrl);
    g_distance_cmd_queue = xQueueCreate(1, sizeof(dist_cmd_t));
    if (g_distance_cmd_queue == NULL) {
        while (1) {}
    }

    xTaskCreate(led_task,          "LED",      128, NULL, 1, NULL);
    xTaskCreate(speed_loop_task,   "SPD_LOOP", 512, NULL, 3,
                &g_speed_loop_task_handle);
    xTaskCreate(distance_task,     "DIST",     384, NULL, 4,
                &g_distance_task_handle);
    xTaskCreate(distance_key_task, "DIST_KEY", 192, NULL, 2, NULL);
    xTaskCreate(oled_task,         "OLED",     512, NULL, 1, NULL);
#if SPEED_DEBUG_PRINT_ENABLE
    xTaskCreate(debug_print,       "DEBUG",    512, NULL, 1, NULL);
#endif

    vTaskStartScheduler();
    while (1) {}
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  ISR 分发
 * ═══════════════════════════════════════════════════════════════════════════ */

/* GROUP1: 右轮编码器 GPIO 双边沿中断 (MPU6050 已移除) */
void GROUP1_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    if (encoder_right_int_is_pending()) {
        encoder_right_irq_handler();
    }

    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

/* TIMER_0 10ms 节拍 → 唤醒速度环 */
void TIMER_0_INST_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    switch (DL_TimerG_getPendingInterrupt(TIMER_0_INST)) {
    case DL_TIMER_IIDX_ZERO:
        if (g_speed_loop_task_handle != NULL) {
            vTaskNotifyGiveFromISR(g_speed_loop_task_handle,
                                   &xHigherPriorityTaskWoken);
        }
        break;
    default:
        break;
    }

    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  FreeRTOS 钩子
 * ═══════════════════════════════════════════════════════════════════════════ */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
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
    static StackType_t uxTimerTaskStack[configTIMER_TASK_STACK_DEPTH];

    *ppxTimerTaskTCBBuffer = &xTimerTaskTCB;
    *ppxTimerTaskStackBuffer = uxTimerTaskStack;
    *pulTimerTaskStackSize = configTIMER_TASK_STACK_DEPTH;
}
