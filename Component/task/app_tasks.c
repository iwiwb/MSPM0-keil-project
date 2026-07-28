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
 * TRACK执行循迹service并检测直角弯；遇到直角时先直行再角度闭环转向90°。
 * SPD_LOOP只执行速度service。
 */
#include "FreeRTOS.h"
#include "task.h"
#include "ti_msp_dl_config.h"
#include "task/app_tasks.h"
#include "control/line_tracking_config.h"
#include "control/yaw_control.h"
#include "encoder/encoder.h"
#include "icm20602/icm20602.h"
#include "led/key.h"
#include "led/led.h"
#include "oled/oled.h"
#include "service/attitude_service.h"
#include "service/line_tracking_service.h"
#include "service/speed_service.h"
#include "service/yaw_loop_service.h"
#include "tb6612/tb6612.h"
#include "UART/uart0.h"
#include "common/i2c_bus.h"
#include "common/util.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

/* ═══════════════════════════════════════════════════════════════════════════
 *  参数与状态
 * ═══════════════════════════════════════════════════════════════════════════ */

#define TRACKING_DEBUG_PRINT_ENABLE 0

static const int32_t g_tracking_distance_presets[] = {
    50000, 100000, 150000, 200000
};
#define TRACKING_PRESET_COUNT \
    (sizeof(g_tracking_distance_presets) / sizeof(g_tracking_distance_presets[0]))

static TaskHandle_t g_tracking_task_handle = NULL;
static TaskHandle_t g_speed_loop_task_handle = NULL;
static TaskHandle_t g_attitude_task_handle = NULL;
static volatile uint8_t g_distance_preset_index = 0U;



/* 直角弯参数在 line_tracking_config.h 中定义。 */

/* ═══════════════════════════════════════════════════════════════════════════
 *  对外控制 API
 * ═══════════════════════════════════════════════════════════════════════════ */

bool app_tasks_set_wheel_speed_target(int32_t left_rpm, int32_t right_rpm)
{
    if (line_tracking_service_is_active_snapshot()) {
        return false;
    }
    return speed_service_set_target(left_rpm, right_rpm);
}

bool app_tasks_start_line_tracking(int32_t target_counts, int32_t base_rpm)
{
    return line_tracking_service_start(target_counts, base_rpm);
}

bool app_tasks_set_yaw_target(int32_t base_speed_rpm, int32_t target_yaw_deg10)
{
    return yaw_loop_service_set_target(base_speed_rpm, target_yaw_deg10);
}

int app_tasks_wait_yaw_settled(uint32_t timeout_ms)
{
    TickType_t start_tick = xTaskGetTickCount();
    TickType_t timeout_ticks = pdMS_TO_TICKS(timeout_ms);

    for (;;) {
        bool done = yaw_loop_service_is_settled() &&
                    speed_service_wheels_stopped_snapshot();
        if (done) {
            return 0;
        }
        if (timeout_ms == 0U) {
            return 1;
        }
        if ((xTaskGetTickCount() - start_tick) >= timeout_ticks) {
            return 0;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  对外状态快照 API
 * ═══════════════════════════════════════════════════════════════════════════ */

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

bool app_tasks_get_attitude(app_attitude_t *out)
{
    return attitude_service_get(out);
}

bool app_tasks_get_yaw_status(app_yaw_status_t *out)
{
    return yaw_loop_service_get_status(out);
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  直角弯检测
 * ═══════════════════════════════════════════════════════════════════════════ */
/* 直角弯状态机 */
typedef enum {
    CORNER_IDLE,               /**< 正常灰度循迹 */
    CORNER_ADVANCE,            /**< 检测到直角，直行一段距离 */
    CORNER_TURN_WAIT_ATTITUDE, /**< 制动并等待有效yaw */
    CORNER_TURN_ACTIVE         /**< 原地角度闭环转向90° */
} corner_state_t;

static corner_state_t g_corner_state = CORNER_IDLE;
static uint8_t g_corner_detect_count = 0U;  /**< 连续检测到直角的帧数 */
static int32_t g_corner_advance_start = 0;  /**< 直行段起始编码器平均值 */
static int8_t g_corner_direction = 0;       /**< +1=左转，-1=右转 */

/* 直角弯参数。 */
#define CORNER_ADVANCE_COUNTS               3500  /* 检测到直角后直行编码器计数 */
#define CORNER_DETECT_FRAMES                  1  /* 连续确认帧数，去抖 */
#define CORNER_TURN_TARGET_DEG10             900  /* 90° = 900个0.1° */
/** 检查当前灰度帧是否为直角弯。返回+1=左弯，-1=右弯，0=否。 */
static int8_t detect_corner(const app_line_tracking_status_t *status)
{
    uint8_t mask = status->digital_mask;
    uint8_t strong = status->strong_channel_count;

    /* 需要足够多的黑色通道且不是8路全黑（横线） */
    if (strong < 4 || mask == 0x00) {
        return 0;
    }

    /* 左4路全黑 → 左弯 */
    if ((mask & 0x0F) == 0x00 && (mask & 0xF0) != 0x00) {
        return 1;
    }
    /* 右4路全黑 → 右弯 */
    if ((mask & 0xF0) == 0x00 && (mask & 0x0F) != 0x00) {
        return -1;
    }
    return 0;
}

/**
 * 机动期间只推进原循迹的总距离，不运行灰度PD。
 * @return true=原定距仍在运行；false=已达到总距离并结束机动。
 */
static bool corner_update_total_distance(void)
{
    app_line_tracking_status_t status;

    line_tracking_service_step_10ms();
    if (!app_tasks_get_line_tracking_status(&status) || !status.active) {
        (void)speed_service_set_target(0, 0);
        line_tracking_service_resume();
        g_corner_state = CORNER_IDLE;
        return false;
    }
    return true;
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  FreeRTOS 任务
 * ═══════════════════════════════════════════════════════════════════════════ */

static void led_task(void *pvParameters)
{
    (void)pvParameters;
    for (;;) {
        led_toggle();
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

/** ICM20602 1kHz异步读取 + Mahony解算 + 姿态发布。 */
static void attitude_task(void *pvParameters)
{
    (void)pvParameters;

    vTaskDelay(pdMS_TO_TICKS(200));
    if (icm20602_init() != 0) {
        attitude_service_publish_invalid();
        for (;;) {
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }
    i2c0_enable_int();
    attitude_service_reset();
    (void)ulTaskNotifyTake(pdTRUE, 0);

    for (;;) {
        if (icm20602_async_start() != 0) {
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2));
        if (icm20602_async_is_complete()) {
            icm_attitude_t att;
            if (icm20602_async_finish(&att) == 0) {
                attitude_service_process_sample(att.pitch, att.roll, att.yaw);
            }
        }
    }
}

/** PA18选择距离；PB21只在停止状态启动。 */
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
            !line_tracking_service_is_active_snapshot() &&
            g_corner_state == CORNER_IDLE) {
            int32_t target =
                g_tracking_distance_presets[g_distance_preset_index];
            (void)app_tasks_start_line_tracking(
                target, LINE_TRACKING_DEFAULT_BASE_RPM);
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/**
 * 外环任务：等待10ms节拍，执行循迹或直角机动，再通知速度环。
 * 直角状态机：IDLE → ADVANCE → TURN → IDLE
 */
static void tracking_task(void *pvParameters)
{
    (void)pvParameters;

    NVIC_SetPriority(TIMER_0_INST_INT_IRQN, 3);
    NVIC_ClearPendingIRQ(TIMER_0_INST_INT_IRQN);
    NVIC_EnableIRQ(TIMER_0_INST_INT_IRQN);
    DL_TimerG_startCounter(TIMER_0_INST);

    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        switch (g_corner_state) {
        case CORNER_IDLE: {
            line_tracking_service_step_10ms();

            /* 仅在循迹运行中检测直角弯。 */
            app_line_tracking_status_t status;
            if (app_tasks_get_line_tracking_status(&status) && status.active) {
                int8_t dir = detect_corner(&status);
                if (dir != 0) {
                    if (++g_corner_detect_count >= CORNER_DETECT_FRAMES) {
                        g_corner_direction = dir;
                        g_corner_state = CORNER_ADVANCE;
                        g_corner_detect_count = 0U;
                        line_tracking_service_pause();

                        speed_service_state_t speed = {0};
                        (void)speed_service_get_state(&speed);
                        g_corner_advance_start =
                            (int32_t)(((int64_t)speed.left_count +
                                       speed.right_count) / 2);
                    }
                } else {
                    g_corner_detect_count = 0U;
                }
            }
            break;
        }

        case CORNER_ADVANCE: {
            if (!corner_update_total_distance()) {
                break;
            }

            /* 两轮同速直行，直到达到直行段计数。 */
            (void)speed_service_set_target(LINE_TRACKING_DEFAULT_BASE_RPM,
                                           LINE_TRACKING_DEFAULT_BASE_RPM);
            speed_service_state_t speed = {0};
            (void)speed_service_get_state(&speed);
            int32_t current_avg =
                (int32_t)(((int64_t)speed.left_count + speed.right_count) / 2);
            int32_t travelled = current_avg - g_corner_advance_start;
            if (travelled < 0) {
                travelled = -travelled;
            }
            if (travelled >= CORNER_ADVANCE_COUNTS) {
                /* 直行完成后立即制动；姿态无效时原地等待，不再沿用直行目标。 */
                (void)speed_service_set_target(0, 0);
                g_corner_state = CORNER_TURN_WAIT_ATTITUDE;
            }
            break;
        }

        case CORNER_TURN_WAIT_ATTITUDE: {
            if (!corner_update_total_distance()) {
                break;
            }

            /* 用户选择一直等待：等待期间保持制动，直到姿态有效。 */
            (void)speed_service_set_target(0, 0);
            app_attitude_t att;
            if (app_tasks_get_attitude(&att) && att.valid) {
                int32_t target_yaw = yaw_normalize_deg10(
                    att.yaw_deg10 +
                    g_corner_direction * CORNER_TURN_TARGET_DEG10);
                if (yaw_loop_service_set_target(0, target_yaw)) {
                    g_corner_state = CORNER_TURN_ACTIVE;
                }
            }
            break;
        }

        case CORNER_TURN_ACTIVE: {
            if (!corner_update_total_distance()) {
                break;
            }

            /* 10ms执行yaw角环，并把base+-turn转换成左右轮目标。 */
            (void)yaw_loop_service_step_10ms();

            app_yaw_status_t yaw = {0};
            if (app_tasks_get_yaw_status(&yaw) && yaw.enabled) {
                if (!yaw.attitude_valid) {
                    (void)speed_service_set_target(0, 0);
                } else {
                    int32_t left = yaw.base_speed_rpm - yaw.turn_rpm;
                    int32_t right = yaw.base_speed_rpm + yaw.turn_rpm;
                    (void)speed_service_set_target_with_ff(
                        left, right, yaw.speed_ff_enable);
                }
            }

            if (yaw_loop_service_is_settled() &&
                speed_service_wheels_stopped_snapshot()) {
                /* 转向完成，清零角环输出并恢复原循迹PD。 */
                (void)speed_service_set_target(0, 0);
                (void)yaw_loop_service_set_target(0, 0);
                line_tracking_service_resume();
                g_corner_state = CORNER_IDLE;
            }
            break;
        }

        default:
            g_corner_state = CORNER_IDLE;
            break;
        }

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
    app_attitude_t att;
    bool attitude_seen = false;

    OLED_Init();
    OLED_Clear();
    OLED_vsprint(0, 0, 16, "Gray+Yaw Init");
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

            /* 第0行：距离档位和剩余计数 */
            OLED_vsprint(0, 0, 16, "S:%ld R:%ld",
                         (long)selected,
                         (long)status.remaining_counts);
            /* 第1行：位置和turn */
            OLED_vsprint(0, 16, 16, "P:%ld T:%ld",
                         (long)status.line_position,
                         (long)status.turn_rpm);
            /* 第2行：左右轮目标或yaw角度 */
            if (app_tasks_get_attitude(&att)) {
                attitude_seen = true;
            }
            if (g_corner_state != CORNER_IDLE && attitude_seen) {
                OLED_vsprint(0, 32, 16, "Y:%ld",
                             (long)(att.valid ? att.yaw_deg10 : 0));
            } else {
                OLED_vsprint(0, 32, 16, "L:%ld R:%ld",
                             wheel_ok ? (long)wheel.left_target_rpm : 0L,
                             wheel_ok ? (long)wheel.right_target_rpm : 0L);
            }
            /* 第3行：状态 */
            const char *state_str;
            if (g_corner_state == CORNER_ADVANCE) {
                state_str = "ADVANCE";
            } else if (g_corner_state == CORNER_TURN_WAIT_ATTITUDE) {
                state_str = "YAW WAIT";
            } else if (g_corner_state == CORNER_TURN_ACTIVE) {
                state_str = "TURN";
            } else if (!attitude_seen) {
                state_str = "ICM...";
            } else if (status.active) {
                state_str = "TRACK";
            } else if (status.reached) {
                state_str = "DONE";
            } else {
                state_str = "STOP";
            }
            OLED_vsprint(0, 48, 16, "%s", state_str);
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

/* ═══════════════════════════════════════════════════════════════════════════
 *  任务创建与启动
 * ═══════════════════════════════════════════════════════════════════════════ */

void app_tasks_start(void)
{
    if (!speed_service_init() || !line_tracking_service_init() ||
        !attitude_service_init() || !yaw_loop_service_init()) {
        tb6612_brake();
        while (1) {}
    }

    BaseType_t create_ok = pdPASS;

    if (xTaskCreate(tracking_task, "TRACK", 768, NULL, 3,
                    &g_tracking_task_handle) != pdPASS) {
        create_ok = pdFAIL;
    }
    if (xTaskCreate(speed_loop_task, "SPD_LOOP", 512, NULL, 4,
                    &g_speed_loop_task_handle) != pdPASS) {
        create_ok = pdFAIL;
    }
    if (xTaskCreate(attitude_task, "MPU", 512, NULL, 2,
                    &g_attitude_task_handle) != pdPASS) {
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

/* ═══════════════════════════════════════════════════════════════════════════
 *  ISR 分发
 * ═══════════════════════════════════════════════════════════════════════════ */

/** 右编码器GPIO双边沿中断 + ICM20602 INT引脚。 */
void GROUP1_IRQHandler(void)
{
    BaseType_t higher_priority_task_woken = pdFALSE;

    if (encoder_right_int_is_pending()) {
        encoder_right_irq_handler();
    }

    if (icm20602_int_is_pending()) {
        icm20602_int_clear();
        if (g_attitude_task_handle != NULL) {
            vTaskNotifyGiveFromISR(g_attitude_task_handle,
                                   &higher_priority_task_woken);
        }
    }

    portYIELD_FROM_ISR(higher_priority_task_woken);
}

/** I2C0控制器中断：ICM20602异步读取完成。 */
void I2C_0_INST_IRQHandler(void)
{
    BaseType_t higher_priority_task_woken = pdFALSE;

    i2c0_irq_handler();

    if (icm20602_async_is_complete() && g_attitude_task_handle != NULL) {
        vTaskNotifyGiveFromISR(g_attitude_task_handle,
                               &higher_priority_task_woken);
    }

    portYIELD_FROM_ISR(higher_priority_task_woken);
}

/** TIMG12每10ms只通知TRACK。 */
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

/* ═══════════════════════════════════════════════════════════════════════════
 *  FreeRTOS 钩子与静态分配回调
 * ═══════════════════════════════════════════════════════════════════════════ */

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