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
 *          4. 合成循迹外环 base_rpm ± turn_rpm 为左右轮目标并下发；
 *          5. 仲裁手动/循迹两种运动模式，互斥写速度目标。
 *
 *          分层约定（详见 docs/灰度循迹工程总结.md）：
 *          app_tasks -> service(FreeRTOS 适配) -> control(纯算法) -> pid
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
#include "common/util.h"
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
#include <stdlib.h>
#include <string.h>

/* ═══════════════════════════════════════════════════════════════════════════
 *  模块参数与状态
 * ═══════════════════════════════════════════════════════════════════════════ */

/* ── 循迹应用参数：只决定按键默认行为，不属于循迹 PID 参数 ── */
#define TRACKING_DEBUG_PRINT_ENABLE       1   /**< 1=每 100ms 输出 UART 遥测 */
#define TRACKING_DEFAULT_BASE_RPM         50  /**< PB21 启动时使用的基础速度 */
/* 最终轮速目标只限制加速，减速/制动立即执行，避免重捕后单轮突然提速。 */
#define TRACKING_WHEEL_ACCEL_RPM_PER_TICK 2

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
static volatile uint32_t g_control_overruns = 0U;

/* ── 调参专用状态（调试分支临时） ── */
static volatile int32_t g_tune_base_rpm = TRACKING_DEFAULT_BASE_RPM; /* BASE 命令设 */
static volatile int32_t g_tune_distance = 50000;                    /* DIST 命令设 */
static volatile bool g_runaway = false;    /* PB21 跑飞标记，CLR 清除 */

/* ═══════════════════════════════════════════════════════════════════════════
 *  对外控制 API：转发到 service 层。
 * ═══════════════════════════════════════════════════════════════════════════ */

/**
 * @brief  设置手动双轮目标速度。
 * @param  left_rpm  左轮目标 RPM（正=前进，负=后退，0=停止）
 * @param  right_rpm 右轮目标 RPM
 * @return true=目标已写入速度服务
 * @note   目标非零时自动解除紧急制动锁存。
 */
bool app_tasks_set_wheel_speed_target(int32_t left_rpm, int32_t right_rpm)
{
    if (left_rpm != 0 || right_rpm != 0) {
        speed_service_clear_emergency_stop();
    }
    return speed_service_set_target(left_rpm, right_rpm);
}

/**
 * @brief  启动"定距 + 灰度循线"。
 * @param  target_counts 本次运行的编码器目标计数，必须大于 0
 * @param  base_rpm      左右轮公共基础速度；循迹外环只输出差速修正
 * @return true=START 命令已投递
 * @note   对外只暴露"距离 + 基础速度"。制动余量属 service 内部策略。
 *         新的显式 START 允许解除上一次故障的 ESTOP。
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
 * @brief  按键任务（优先级 2）：10ms 轮询。
 *
 * 调试分支：PB21 = 跑飞信号，按下立即 ESTOP 锁存 + 循迹 abort + 标记
 * g_runaway，遥测输出 runaway=1，脚本据此判定参数不可靠。
 * PA18 仍循环选择距离档位（供 OLED 显示）。启动循迹改用串口 START。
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

        /* PB21：跑飞信号——立即锁存 ESTOP + 中止循迹 + 标记参数不可靠。 */
        if (user_pressed) {
            g_runaway = true;
            speed_service_emergency_stop();
            if (line_tracking_service_is_active_snapshot()) {
                (void)line_tracking_service_abort();
            }
            uart0_sendStr("RUNAWAY PB21 pressed\r\n");
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/** 仅限制轮速绝对值增大；减速立即执行，反转时先回到零。 */
static int32_t tracking_limit_wheel_accel(int32_t current, int32_t target)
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

    int32_t next_abs = current_abs + TRACKING_WHEEL_ACCEL_RPM_PER_TICK;
    if (next_abs > target_abs) {
        next_abs = target_abs;
    }
    return (target < 0) ? -next_abs : next_abs;
}

/**
 * @brief  10ms 循迹外环任务，也是串级控制的时序入口。
 *
 * 执行顺序固定为：
 * 1. 等待 TIMG12 通知并检查通知是否积压；
 * 2. 处理 ESTOP 恢复状态；
 * 3. 更新灰度循迹服务；
 * 4. 将本周期最新轮速目标（base ± turn）合成并写入 speed_service；
 * 5. 最后通知 SPD_LOOP 执行速度内环。
 *
 * 任何分支都不能在非零旧目标仍有效时跳过速度任务通知。
 */
static void tracking_task(void *pvParameters)
{
    (void)pvParameters;

    NVIC_SetPriority(TIMER_0_INST_INT_IRQN, 3);
    NVIC_ClearPendingIRQ(TIMER_0_INST_INT_IRQN);
    NVIC_EnableIRQ(TIMER_0_INST_INT_IRQN);
    DL_TimerG_startCounter(TIMER_0_INST);

    /* 循迹从活跃变停止的那个周期写一次 (0,0) 制动，之后不再干扰手动
     * API 目标。用边沿而非持续写，避免停止后覆盖 set_wheel_speed_target。 */
    static bool g_was_tracking = false;
    static int32_t g_applied_left_rpm = 0;
    static int32_t g_applied_right_rpm = 0;

    for (;;) {
        uint32_t notify_count = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        /* 通知积压表示 10ms 实时约束已经破坏：不重放过期周期，立即停车。 */
        if (notify_count > 1U) {
            g_control_overruns += notify_count - 1U;
            speed_service_emergency_stop();
            if (line_tracking_service_is_active_snapshot()) {
                (void)line_tracking_service_abort();
            }
            line_tracking_service_step_10ms();
            if (g_speed_loop_task_handle != NULL) {
                xTaskNotifyGive(g_speed_loop_task_handle);
            }
            continue;
        }

        /* 速度任务独立触发 ESTOP 后，上层同步撤销循迹运行状态。 */
        if (speed_service_is_emergency_stopped() &&
            line_tracking_service_is_active_snapshot()) {
            (void)line_tracking_service_abort();
        }

        /* 停止状态也扫描并发布灰度预览，但不会覆盖其他模式速度目标。 */
        line_tracking_service_step_10ms();

        line_tracking_service_state_t tracking;
        if (!line_tracking_service_get_state(&tracking)) {
            /* 状态队列异常时不能沿用上一周期轮速。 */
            speed_service_emergency_stop();
            (void)line_tracking_service_abort();
            g_was_tracking = false;
            g_applied_left_rpm = 0;
            g_applied_right_rpm = 0;
        } else if (tracking.active) {
            if (!tracking.output_valid ||
                tracking.fault != LINE_TRACK_FAULT_NONE) {
                /* 活动状态却没有有效 base/turn，按控制链故障锁存制动。 */
                speed_service_emergency_stop();
                (void)line_tracking_service_abort();
                g_was_tracking = false;
            } else {
                /* 合成 left=base-turn、right=base+turn 后下发速度内环。 */
                int32_t left_rpm = util_clamp_i64_to_i32(
                    (int64_t)tracking.base_rpm - tracking.turn_rpm);
                int32_t right_rpm = util_clamp_i64_to_i32(
                    (int64_t)tracking.base_rpm + tracking.turn_rpm);
                g_applied_left_rpm = tracking_limit_wheel_accel(
                    g_applied_left_rpm, left_rpm);
                g_applied_right_rpm = tracking_limit_wheel_accel(
                    g_applied_right_rpm, right_rpm);
                (void)speed_service_set_target(g_applied_left_rpm,
                                               g_applied_right_rpm);
                g_was_tracking = true;
            }
        } else if (g_was_tracking) {
            /* 刚从循迹变为停止（到达/中止/故障）：写一次 (0,0) 制动，
             * 之后不再写，避免覆盖手动 set_wheel_speed_target 的目标。 */
            (void)speed_service_set_target(0, 0);
            g_was_tracking = false;
            g_applied_left_rpm = 0;
            g_applied_right_rpm = 0;
        }

        /* 即使 ADC/循迹故障也必须走到这里，让速度环执行停车目标。 */
        if (g_speed_loop_task_handle != NULL) {
            xTaskNotifyGive(g_speed_loop_task_handle);
        }
    }
}

/**
 * @brief  双轮速度内环任务。
 *
 * 正常情况下每次只收到 TRACK 发来的一个 10ms 通知。连续 30ms 无
 * 通知或一次取到多个通知均说明串级节拍异常，必须锁存 ESTOP 而不能
 * 压缩执行。
 */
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
            /* 左右目标来自 task 胶水层合成后的速度服务快照。 */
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
 * base/turn 用于观察外环，l/r 用于核对胶水层合成结果，travel/remain
 * 用于核对定距状态；遥测频率低于控制频率，避免串口阻塞 10ms 控制任务。
 */
static void debug_task(void *pvParameters)
{
    (void)pvParameters;
    app_line_tracking_status_t status;
    app_wheel_speed_t wheel;
    char buffer[320];
    uint32_t sequence = 0U;

    for (;;) {
        if (app_tasks_get_line_tracking_status(&status) &&
            app_tasks_get_wheel_speed(&wheel)) {
            snprintf(buffer, sizeof(buffer),
                     "TEL seq=%lu t=%lu estop=%u runaway=%u en=%u valid=%u line=%u mask=%u str=%lu peak=%u strong=%u pos=%ld err=%ld base=%ld req=%ld blend=%u turn=%ld l=%ld r=%ld lm=%ld rm=%ld travel=%ld remain=%ld fault=%u ov=%lu\r\n",
                     (unsigned long)sequence++,
                     (unsigned long)xTaskGetTickCount(),
                     speed_service_is_emergency_stopped() ? 1U : 0U,
                     g_runaway ? 1U : 0U,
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
                     (long)status.requested_turn_rpm,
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

/* ── 调试分支临时：串口命令解析任务 ── */
#define CMD_BUF_LEN 64

/** 输出帮助。 */
static void cmd_help(void)
{
    uart0_sendStr(
        "PIDL <kp> <ki> <kd>  set high-error PID (milli)\r\n"
        "KPL <kp> <threshold>  set low-error Kp/threshold\r\n"
        "OUTL <rpm>           turn limit; 0=dynamic\r\n"
        "DBL <pos>            set position deadband\r\n"
        "POSF <pos>           set position LPF cutoff; 0=off\r\n"
        "TSL <up> <down>      turn slew per 10ms\r\n"
        "BASE <rpm>           set base speed\r\n"
        "DIST <counts>        set target distance\r\n"
        "START                start tracking(BASE+DIST)\r\n"
        "STOP                 stop tracking\r\n"
        "CLR                  clear ESTOP+runaway\r\n"
        "ESTOP                emergency stop\r\n"
        "HELP                 this help\r\n");
}

/** 解析并执行一行命令。 */
static void cmd_execute(char *line)
{
    char *cmd = strtok(line, " \t\r\n");
    if (cmd == NULL) {
        return;
    }
    char *a1 = strtok(NULL, " \t\r\n");
    char *a2 = strtok(NULL, " \t\r\n");
    char *a3 = strtok(NULL, " \t\r\n");

    if (strcmp(cmd, "HELP") == 0 || strcmp(cmd, "?") == 0) {
        cmd_help();
    } else if (strcmp(cmd, "PIDL") == 0 && a1 && a2 && a3) {
        line_tracking_service_set_pid(atoi(a1), atoi(a2), atoi(a3));
        uart0_sendStr("OK PIDL\r\n");
    } else if (strcmp(cmd, "KPL") == 0 && a1 && a2) {
        line_tracking_service_set_low_gain(atoi(a1), atoi(a2));
        uart0_sendStr("OK KPL\r\n");
    } else if (strcmp(cmd, "OUTL") == 0 && a1) {
        line_tracking_service_set_turn_limit(atoi(a1));
        uart0_sendStr("OK OUTL\r\n");
    } else if (strcmp(cmd, "DBL") == 0 && a1) {
        line_tracking_service_set_deadband(atoi(a1));
        uart0_sendStr("OK DBL\r\n");
    } else if (strcmp(cmd, "POSF") == 0 && a1) {
        line_tracking_service_set_position_filter(atoi(a1));
        uart0_sendStr("OK POSF\r\n");
    } else if (strcmp(cmd, "TSL") == 0 && a1) {
        int32_t rise = atoi(a1);
        int32_t fall = a2 ? atoi(a2) : rise;
        line_tracking_service_set_turn_slew(rise, fall);
        uart0_sendStr("OK TSL\r\n");
    } else if (strcmp(cmd, "BASE") == 0 && a1) {
        g_tune_base_rpm = atoi(a1);
        uart0_sendStr("OK BASE\r\n");
    } else if (strcmp(cmd, "DIST") == 0 && a1) {
        g_tune_distance = atoi(a1);
        uart0_sendStr("OK DIST\r\n");
    } else if (strcmp(cmd, "START") == 0) {
        g_runaway = false;
        int32_t base = g_tune_base_rpm;
        int32_t dist = g_tune_distance;
        if (app_tasks_start_line_tracking(dist, base)) {
            uart0_sendStr("OK START\r\n");
        } else {
            uart0_sendStr("FAIL START\r\n");
        }
    } else if (strcmp(cmd, "STOP") == 0) {
        (void)app_tasks_abort_line_tracking();
        uart0_sendStr("OK STOP\r\n");
    } else if (strcmp(cmd, "CLR") == 0) {
        g_runaway = false;
        speed_service_clear_emergency_stop();
        uart0_sendStr("OK CLR\r\n");
    } else if (strcmp(cmd, "ESTOP") == 0) {
        speed_service_emergency_stop();
        (void)app_tasks_abort_line_tracking();
        uart0_sendStr("OK ESTOP\r\n");
    } else {
        uart0_sendStr("ERR unknown cmd\r\n");
    }
}

/**
 * @brief 串口命令解析任务：逐字节拼行，遇到 \r/\n 执行。
 * @note  调试分支临时，生产版删除。
 */
static void cmd_task(void *pvParameters)
{
    (void)pvParameters;
    char buf[CMD_BUF_LEN];
    int len = 0;

    uart0_sendStr("LINE PID TUNE READY (HELP for commands)\r\n");

    for (;;) {
        uint8_t b;
        if (!uart0_getchar(&b, portMAX_DELAY)) {
            continue;
        }
        /* 回显 */
        char echo[2] = {(char)b, 0};
        uart0_sendStr(echo);
        if (b == '\r' || b == '\n') {
            if (len > 0) {
                buf[len] = 0;
                cmd_execute(buf);
                len = 0;
            }
            continue;
        }
        if (len < CMD_BUF_LEN - 1) {
            buf[len++] = (char)b;
        }
    }
}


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
    if (xTaskCreate(cmd_task, "CMD", 384, NULL, 1, NULL) != pdPASS) {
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
