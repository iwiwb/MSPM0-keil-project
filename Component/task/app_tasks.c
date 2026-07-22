/* ============================================================================
 *   闲鱼定制 小研分享屋
 *   任何非闲鱼小研分享屋出售的均为盗版
 *   正式比赛代码绑定机器绑定芯片，任何二手出售均无效
 *   请认准正版
 * ============================================================================ */

/**
 * @file    app_tasks.c
 * @brief   FreeRTOS 任务入口、ISR 分发与应用层 API 转发。
 *
 * @details 本文件是应用层与 service/control 层之间的胶水层，职责：
 *          1. 创建所有 FreeRTOS 任务并启动调度器；
 *          2. 保存任务句柄，承担 ISR -> 任务通知的分发；
 *          3. 对外暴露统一的 app_tasks_* API，转发到对应 service；
 *          4. 仲裁手动/循迹两种运动模式，互斥写速度目标。
 *
 *          分层约定（详见 docs/灰度循迹工程总结.md）：
 *          app_tasks(任务调度/模式仲裁)
 *              -> service(RTOS、硬件与安全)
 *              -> control(纯算法) -> pid
 *          本文件不计算灰度位置、base/turn或左右轮目标。
 *
 *          控制链路节拍（TIMG12 10ms 统一驱动）：
 *          TIMG12 -> TRACK -> SPD_LOOP
 *          外环先更新目标，再通知速度内环执行，避免时序错位。
 *          KEY 任务独立 10ms 轮询按键，经模式仲裁启动/中止循迹。
 *
 *          安全原则：任一控制状态、通知节拍或任务创建异常都不得沿用
 *          旧轮速，故障路径必须锁存紧急制动；新的显式 START 命令才
 *          允许解除锁存。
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

/* ═══════════════════════════════════════════════════════════════════════════
 *  模块参数与状态
 * ═══════════════════════════════════════════════════════════════════════════ */

/* 遥测开关与PB21默认速度只服务于按键实车测试，不属于control参数。 */
#define TRACKING_DEBUG_PRINT_ENABLE       0   /**< 1=每100ms输出UART遥测 */
#define TRACKING_TEST_BASE_RPM           120   /**< PB21测试直线基础速度 */

/* 测试速度定义在task，但仍必须服从service公开START接口的安全上限。 */
#if TRACKING_TEST_BASE_RPM < 1 || \
    TRACKING_TEST_BASE_RPM > LINE_TRACKING_MAX_BASE_RPM
#error "TRACKING_TEST_BASE_RPM must be within line tracking base range"
#endif

/*
 * PA18 可选择的定距档位（编码器累计计数平均值，非毫米/厘米）。
 * 仅用于按键测试，一个数组即可，个数由 sizeof 推导。
 */
static const int32_t g_tracking_distance_presets[] = {50000, 100000, 150000, 200000};
#define TRACKING_PRESET_COUNT \
    (sizeof(g_tracking_distance_presets) / sizeof(g_tracking_distance_presets[0]))

/* ISR 通过任务句柄建立 TIMG12 → 外环 → 速度内环 的通知链。 */
static TaskHandle_t g_tracking_task_handle = NULL;  /* TRACK：TIMG12 通知 */
static TaskHandle_t g_speed_loop_task_handle = NULL;/* SPD_LOOP：由 TRACK 通知 */

/* g_distance_preset_index 会被按键任务写、状态 getter 读，用临界区保护。 */
static volatile uint8_t g_distance_preset_index = 0U;
/* TRACK一次取到超过1个通知时，累计被丢弃的过期10ms控制周期数。 */
static volatile uint32_t g_control_overruns = 0U;

/* ═══════════════════════════════════════════════════════════════════════════
 *  对外控制 API：转发到 service 层。
 * ═══════════════════════════════════════════════════════════════════════════ */

/**
 * @brief  设置手动双轮目标速度。
 * @param  left_rpm  左轮目标 RPM（正=前进，负=后退，0=停止）
 * @param  right_rpm 右轮目标 RPM
 * @return true=目标已接受
 * @note   循迹active时拒绝非零目标；(0,0)会立即停车并投递ABORT。
 */
bool app_tasks_set_wheel_speed_target(int32_t left_rpm, int32_t right_rpm)
{
    if (line_tracking_service_is_active_snapshot()) {
        /* 循迹期间service是速度目标唯一写者。手动零目标立即停车并同步
         * ABORT；手动非零目标直接拒绝，禁止两个模式互相覆盖。 */
        if (left_rpm == 0 && right_rpm == 0) {
            bool stopped = speed_service_set_target(0, 0);
            bool aborted = line_tracking_service_abort();
            return stopped && aborted;
        }
        return false;
    }

    if (left_rpm != 0 || right_rpm != 0) {
        speed_service_clear_emergency_stop();
    }
    return speed_service_set_target(left_rpm, right_rpm);
}

/**
 * @brief  启动"定距 + 灰度循线"。
 * @param  target_counts 本次运行的编码器目标计数，必须大于 0
 * @param  base_rpm      直线基础速度；control会据此规划弯速和左右轮目标
 * @return true=START 命令已投递
 * @note   对外只暴露"距离 + 基础速度"，其余参数集中在config头。
 *         新的显式START允许解除上一次故障的ESTOP。
 */
bool app_tasks_start_line_tracking(int32_t target_counts, int32_t base_rpm)
{
    if (line_tracking_service_start(target_counts, base_rpm)) {
        speed_service_clear_emergency_stop();
        return true;
    }
    return false;
}

/**
 * @brief  请求中止当前循迹；service 在下一个 10ms 周期消费 ABORT 命令。
 * @return true=已投递 ABORT
 */
bool app_tasks_abort_line_tracking(void)
{
    return line_tracking_service_abort();
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  对外状态快照 API：只读 getter，把 service 内部类型逐字段映射为
 *  应用层结构体，不暴露 PID/PWM/队列等内部状态。
 * ═══════════════════════════════════════════════════════════════════════════ */

/** 读取速度服务最近发布的实测速度、目标速度和停车状态快照。 */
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

/**
 * 汇总循迹服务状态、PA18 当前距离档位和控制任务超期计数，供 UI 读取。
 * service 内部的 raw/normalized 等调试字段不向应用层暴露。
 */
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
    out->requested_turn_rpm = state.requested_turn_rpm;
    out->line_strength = state.line_strength;
    out->line_peak_strength = state.line_peak_strength;
    out->strong_channel_count = state.strong_channel_count;
    out->digital_mask = state.digital_mask;
    out->active = state.active;
    out->reached = state.reached;
    out->output_valid = state.output_valid;
    out->line_detected = state.line_detected;
    out->reacquire_blending = state.reacquire_blending;
    out->fault = state.fault;

    taskENTER_CRITICAL();
    out->control_overruns = g_control_overruns;
    taskEXIT_CRITICAL();
    return true;
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  FreeRTOS 任务入口
 *
 *  控制类任务只做等待/延时/调用 service step；按键、OLED、遥测逻辑
 *  保留在本文件，便于频繁修改。
 * ═══════════════════════════════════════════════════════════════════════════ */

/** 低优先级心跳灯任务：500ms 翻转一次，不参与控制链。 */
static void led_task(void *pvParameters)
{
    (void)pvParameters;
    for (;;) {
        led_toggle();
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

/**
 * @brief  按键任务（优先级 2）：10ms 轮询 PB21 启动/停止与 PA18 距离选择。
 *
 * 复位后 PA18 循环切换距离档位；PB21 启动所选距离循迹，行驶中再次
 * 按下则中止。按键逻辑仅用于台架测试，后续可整体删除。
 */
static void key_task(void *pvParameters)
{
    (void)pvParameters;
    static bool user_key_was = false;
    static bool distance_key_was = false;

    for (;;) {
        bool user_key_now = key_read_user();
        bool distance_key_now = key_read_distance_select();
        bool user_pressed = user_key_now && !user_key_was;
        bool distance_pressed = distance_key_now && !distance_key_was;
        user_key_was = user_key_now;
        distance_key_was = distance_key_now;

        /* PA18：循环选择距离档位。 */
        if (distance_pressed) {
            g_distance_preset_index =
                (uint8_t)((g_distance_preset_index + 1U) % TRACKING_PRESET_COUNT);
        }

        /* PB21：未循迹时启动，循迹中时中止。 */
        if (user_pressed) {
            if (line_tracking_service_is_active_snapshot()) {
                (void)app_tasks_abort_line_tracking();
            } else {
                int32_t target =
                    g_tracking_distance_presets[g_distance_preset_index];
                (void)app_tasks_start_line_tracking(
                    target, TRACKING_TEST_BASE_RPM);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/**
 * @brief 10ms循迹链调度器与节拍安全仲裁器。
 *
 * @details tracking_task不再实现任何循迹策略。service内部完成采样、调用
 * control、下发左右轮目标和故障停车；task只保证外环先于速度内环执行，
 * 并处理通知积压、ESTOP同步和快照异常。
 *
 * @code
 * TIMG12 ISR -> TRACK
 *   1. line_tracking_service_step_10ms()
 *   2. 校验service安全状态
 *   3. 通知SPD_LOOP采编码器并更新PWM
 * @endcode
 */
static void tracking_task(void *pvParameters)
{
    (void)pvParameters;

    /* 任务和service就绪后再开启10ms节拍，防止启动阶段产生无主通知。 */
    NVIC_SetPriority(TIMER_0_INST_INT_IRQN, 3);
    NVIC_ClearPendingIRQ(TIMER_0_INST_INT_IRQN);
    NVIC_EnableIRQ(TIMER_0_INST_INT_IRQN);
    DL_TimerG_startCounter(TIMER_0_INST);

    for (;;) {
        /* pdTRUE一次清空累计通知。正常严格为1；由于无限等待不会返回0。 */
        uint32_t notify_count = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        /* 积压控制周期已经过时，禁止补跑；立即锁存制动并让service
         * 消费ABORT、清空其持有的循迹速度目标。 */
        if (notify_count > 1U) {
            g_control_overruns += notify_count - 1U;
            speed_service_emergency_stop();
            if (line_tracking_service_is_active_snapshot()) {
                (void)line_tracking_service_abort();
            }
            line_tracking_service_step_10ms();
            if (g_speed_loop_task_handle != NULL) {
                /* 即使外环超期也唤醒一次内环，使其立即消费ESTOP/零目标。 */
                xTaskNotifyGive(g_speed_loop_task_handle);
            }
            continue;
        }

        /* 速度内环可独立锁存ESTOP；向上同步ABORT，防止service继续active。 */
        if (speed_service_is_emergency_stopped() &&
            line_tracking_service_is_active_snapshot()) {
            (void)line_tracking_service_abort();
        }

        /* service是唯一外环入口，停止态也会发布无状态灰度预览。 */
        line_tracking_service_step_10ms();

        line_tracking_service_state_t tracking;
        if (!line_tracking_service_get_state(&tracking)) {
            speed_service_emergency_stop();
            (void)line_tracking_service_abort();
        } else if (tracking.active &&
                   (!tracking.output_valid ||
                    tracking.fault != LINE_TRACK_FAULT_NONE)) {
            /* active却没有成功下发控制输出时，禁止速度内环沿用旧目标。 */
            speed_service_emergency_stop();
            (void)line_tracking_service_abort();
        }

        /* 严格保持外环先更新目标、速度内环后消费目标的级联顺序。 */
        if (g_speed_loop_task_handle != NULL) {
            xTaskNotifyGive(g_speed_loop_task_handle);
        }
    }
}

/**
 * @brief  双轮速度内环任务。
 *
 * 正常情况下每次只收到TRACK发来的一个10ms通知。等待30ms返回0表示
 * 外环失联；一次取到大于1表示速度环自身阻塞并积压。两种情况都不能
 * 补算或沿用旧PWM，统一锁存ESTOP并等待新的显式START解除。
 */
static void speed_loop_task(void *pvParameters)
{
    (void)pvParameters;
    for (;;) {
        uint32_t notify_count =
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(30));
        if (notify_count != 1U) {
            /* notify_count==0为超时，>1为积压；均按节拍故障处理。 */
            speed_service_emergency_stop();
            continue;
        }
        speed_service_step_10ms();
    }
}

/** 将循迹故障枚举转换为 OLED 使用的短字符串。 */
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

/**
 * @brief  OLED 状态任务，200ms 刷新一次。
 *
 * 显示所选距离、剩余计数、循迹误差/差速、实际下发的左右目标及故障码。
 * 该任务只读取状态快照，不参与控制决策。
 */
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
            /* 当前选中挡位直接读按键数组，不经循迹状态快照 */
            taskENTER_CRITICAL();
            int32_t selected =
                g_tracking_distance_presets[g_distance_preset_index];
            taskEXIT_CRITICAL();
            OLED_vsprint(0, 0, 16, "S:%ld R:%ld",
                         (long)selected,
                         (long)status.remaining_counts);
            OLED_vsprint(0, 16, 16, "E:%ld T:%ld",
                         (long)status.line_position,
                         (long)status.turn_rpm);
            /* 左右目标由control生成、service下发，这里只读速度快照。 */
            OLED_vsprint(0, 32, 16, "L:%ld R:%ld",
                         wheel_ok ? (long)wheel.left_target_rpm : 0L,
                         wheel_ok ? (long)wheel.right_target_rpm : 0L);
            OLED_vsprint(0, 48, 16, "%s %s O:%lu",
                         status.active ? "TRACK" :
                         (status.reached ? "DONE" : "STOP"),
                         fault_name(status.fault),
                         (unsigned long)status.control_overruns);
        }
        OLED_Refresh();
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

#if TRACKING_DEBUG_PRINT_ENABLE
/**
 * @brief  UART 低频遥测任务，100ms 输出一行带 MCU 时间戳的数据。
 *
 * base/turn用于观察外环，l/r用于核对control最终目标，travel/remain
 * 用于核对定距状态；遥测频率低于控制频率，避免串口阻塞 10ms 控制任务。
 */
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
                     "TEL seq=%lu t=%lu estop=%u en=%u valid=%u line=%u mask=%u str=%lu peak=%u strong=%u pos=%ld err=%ld base=%ld blend=%u turn=%ld l=%ld r=%ld lm=%ld rm=%ld travel=%ld remain=%ld fault=%u ov=%lu\r\n",
                     (unsigned long)sequence++,
                     (unsigned long)xTaskGetTickCount(),
                     speed_service_is_emergency_stopped() ? 1U : 0U,
                     status.active ? 1U : 0U,
                     status.output_valid ? 1U : 0U,
                     status.line_detected ? 1U : 0U,
                     (unsigned int)status.digital_mask,
                     (unsigned long)status.line_strength,
                     (unsigned int)status.line_peak_strength,
                     (unsigned int)status.strong_channel_count,
                     (long)status.line_position,
                     (long)status.steering_error,
                     (long)status.base_rpm,
                     status.reacquire_blending ? 1U : 0U,
                     (long)status.turn_rpm,
                     (long)wheel.left_target_rpm,
                     (long)wheel.right_target_rpm,
                     (long)wheel.left_rpm,
                     (long)wheel.right_rpm,
                     (long)status.travelled_counts,
                     (long)status.remaining_counts,
                     (unsigned int)status.fault,
                     (unsigned long)status.control_overruns);
            uart0_sendStr(buffer);
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
#endif

/* ═══════════════════════════════════════════════════════════════════════════
 *  任务创建与启动
 * ═══════════════════════════════════════════════════════════════════════════ */

/**
 * @brief  初始化服务、创建全部应用任务并启动 FreeRTOS 调度器。
 *
 * 控制链任一服务或任务创建失败都立即制动并停止启动；只有所有任务均
 * 创建成功后才启动调度器和由 TRACK 负责启动的 TIMG12 节拍。
 */
void app_tasks_start(void)
{
    if (!speed_service_init() || !line_tracking_service_init()) {
        tb6612_brake();
        while (1) {}
    }

    BaseType_t create_ok = pdPASS;

    /* SPD_LOOP 优先级高于 TRACK，使外环通知后速度内环立即抢占执行。 */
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
        speed_service_emergency_stop();
        while (1) {}
    }

    vTaskStartScheduler();
    tb6612_brake();
    while (1) {}
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  ISR 分发：只做标志检查 + 任务通知，不在 ISR 中访问阻塞外设。
 *
 *  ISR 中的原则：
 *  1. 尽快返回，不做耗时操作；
 *  2. 不调用可能阻塞的 API；
 *  3. 使用 FromISR 后缀的 FreeRTOS API；
 *  4. 收集 xHigherPriorityTaskWoken，在 ISR 末尾统一做上下文切换。
 * ═══════════════════════════════════════════════════════════════════════════ */

/**
 * @brief  GPIO Group1 中断：转发软件编码器边沿。
 * @note   ISR 只处理编码器，不执行控制算法或队列阻塞操作。
 */
void GROUP1_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    if (encoder_right_int_is_pending()) {
        encoder_right_irq_handler();
    }
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

/**
 * @brief  TIMG12 10ms 中断：只通知 TRACK 任务。
 *
 * 灰度采集、按键和 PID 均在任务上下文执行，避免在 ISR 中阻塞。
 */
void TIMER_0_INST_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    if (DL_TimerG_getPendingInterrupt(TIMER_0_INST) == DL_TIMER_IIDX_ZERO &&
        g_tracking_task_handle != NULL) {
        vTaskNotifyGiveFromISR(g_tracking_task_handle,
                               &xHigherPriorityTaskWoken);
    }
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  FreeRTOS 钩子与静态分配内存回调
 *
 *  当前使用动态内存分配（heap_4），但 configSUPPORT_STATIC_ALLOCATION=1
 *  时仍需提供 vApplicationGetIdleTaskMemory 和 vApplicationGetTimerTaskMemory
 *  回调函数，否则链接失败。
 * ═══════════════════════════════════════════════════════════════════════════ */

/** FreeRTOS 栈溢出钩子：硬件立即制动，禁止继续调度失可信任务。 */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    tb6612_brake();
    while (1) {}
}

/** 为 FreeRTOS 空闲任务提供静态 TCB 和栈，满足静态分配配置。 */
void vApplicationGetIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer,
    StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize)
{
    static StaticTask_t xIdleTaskTCB;
    static StackType_t uxIdleTaskStack[configMINIMAL_STACK_SIZE];
    *ppxIdleTaskTCBBuffer = &xIdleTaskTCB;
    *ppxIdleTaskStackBuffer = uxIdleTaskStack;
    *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
}

/** 为 FreeRTOS 软件定时器任务提供静态 TCB 和栈。 */
void vApplicationGetTimerTaskMemory(StaticTask_t **ppxTimerTaskTCBBuffer,
    StackType_t **ppxTimerTaskStackBuffer, uint32_t *pulTimerTaskStackSize)
{
    static StaticTask_t xTimerTaskTCB;
    static StackType_t uxIdleTaskStack[configTIMER_TASK_STACK_DEPTH];
    *ppxTimerTaskTCBBuffer = &xTimerTaskTCB;
    *ppxTimerTaskStackBuffer = uxIdleTaskStack;
    *pulTimerTaskStackSize = configTIMER_TASK_STACK_DEPTH;
}
