/**
 * @file    app_tasks.c
 * @brief   FreeRTOS 任务入口、ISR 分发与应用层 API 转发。
 *
 * @details 本文件是应用层与 service/control 层之间的胶水层，职责：
 *          1. 创建所有 FreeRTOS 任务并启动调度器；
 *          2. 保存任务句柄，承担 ISR -> 任务通知的分发；
 *          3. 对外暴露统一的 app_tasks_* API，转发到对应 service，
 *             外部调用方无需感知 service 模块名与队列句柄。
 *
 *          分层约定（详见 docs/工程总结.md 第 4 节）：
 *          app_tasks -> service(FreeRTOS 适配) -> control(纯算法) -> pid(通用库)
 *
 *          控制链路节拍（10ms Timer 统一驱动）：
 *          TIMER_0 -> yaw_loop_task -> speed_loop_task
 *          yaw 先更新目标，再通知速度环执行，避免时序错位。
 */

#include "FreeRTOS.h"
#include "task.h"
#include "ti_msp_dl_config.h"
#include "task/app_tasks.h"
#include "led/led.h"
#include "led/key.h"
#include "oled/oled.h"
#include "icm20602/icm20602.h"
#include "common/i2c_bus.h"     /* i2c0_irq_handler (I2C 异步读中断) */
#include "service/attitude_service.h"
#include "service/gimbal_service.h"
#include "common/util.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include "UART/uart0.h"
#include "UART/uart2.h"
#include "UART/uart3.h"
#include "f32c/f32c.h"
#include <stdio.h>

/* ═══════════════════════════════════════════════════════════════════════════
 *  任务句柄：只保存需要被 ISR 通知的任务，其余任务句柄不保留。
 * ═══════════════════════════════════════════════════════════════════════════ */
static TaskHandle_t g_attitude_task_handle = NULL;   /* 姿态任务句柄 (轮询驱动, 保留 ISR 通知框架) */
static TaskHandle_t g_gimbal_task_handle = NULL;    /* 云台任务句柄 (TIMER_0 10ms 中断驱动) */

/* ═══════════════════════════════════════════════════════════════════════════
 *  对外状态快照 API：只读 getter，不暴露 PID/PWM/队列等内部状态。
 * ═══════════════════════════════════════════════════════════════════════════ */

/* 获取最新姿态快照；MPU 未稳定时 valid=false。 */
bool app_tasks_get_attitude(app_attitude_t *out)
{
    return attitude_service_get(out);
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  FreeRTOS 任务入口
 *
 *  控制类任务（attitude/yaw_loop/speed_loop）只做等待/延时/调用 service step；
 *  按键与 OLED 任务逻辑保留在本文件，便于频繁修改。
 * ═══════════════════════════════════════════════════════════════════════════ */

/* LED 心跳任务：500ms 翻转一次，优先级最低。 */
static void led_task(void *pvParameters)
{
    (void)pvParameters;
    for (;;) {
        led_toggle();
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

/* 姿态任务：ICM20602 1kHz 异步读取 (I2C 中断驱动) + Mahony 解算。
 * 流程: 启动异步 I2C 读取 → 阻塞等 I2C 完成通知 → 解算 → 下一帧。
 * I2C 读取在后台传输(~500µs), CPU 此时可被其他任务占用, 不再阻塞轮询。
 * 传感器已配 1kHz 输出 (SMPLRT_DIV=0), 任务以 I2C 完成为节拍(~1kHz)。
 * 复位后等待 pitch/roll/yaw 在稳定窗口内满足阈值才发布姿态。 */
static void attitude_task(void *pvParameters)
{
    (void)pvParameters;
    char buf[64];

    /* 延迟 200ms 等外设稳定后再初始化 ICM20602。 */
    vTaskDelay(pdMS_TO_TICKS(200));
    int init_ret = icm20602_init();
    if (init_ret != 0) {
        /* 初始化失败：发布无效姿态后挂起，避免反复重试 I2C。 */
        attitude_service_publish_invalid();
        for (;;) {
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }
    /* init 用阻塞读; init 完成后才使能 I2C 中断进入异步模式,
     * 避免 i2c0_init() 的 reset 清零 IMASK, 也避免阻塞读被 ISR 干扰。 */
    i2c0_enable_int();

    attitude_service_reset();
    (void)ulTaskNotifyTake(pdTRUE, 0);   /* 清除启动期间残留通知 */
    for (;;) {
        /* 启动异步读取 (非阻塞, 立即返回)。 */
        if (icm20602_async_start() != 0) {
            /* 启动失败 (总线忙): 等一帧重试。 */
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }
        /* 阻塞等 I2C 完成中断通知 (来自 I2C_0_INST_IRQHandler)。
         * 超时兑底 2ms, 防止中断丢失导致死锁。 */
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2));

        /* 检查是否完成 → 解算 → 发布。 */
        if (icm20602_async_is_complete()) {
            icm_attitude_t att;
            if (icm20602_async_finish(&att) == 0) {
                attitude_service_process_sample(att.pitch, att.roll, att.yaw,
                                                 att.yaw_rate_dps);
                snprintf(buf, sizeof(buf), "%7.2f,%7.2f,%7.2f\n",
                         att.pitch, att.roll, att.yaw);
                uart0_sendStr(buf);
            }
        }
    }
}





/* OLED 显示任务：软件 I2C 刷屏耗时，故优先级低、200ms 刷新。
 * 三种显示状态：
 *   1. MPU 稳定中（attitude_seen=false）：提示等待约 20s；
 *   2. MPU 失效（valid=false）：提示检查硬件；
 *   3. 正常：显示 YT/YN/YE/B/T 五行 yaw 闭环状态。 */
static void oled_task(void *pvParameters)
{
    (void)pvParameters;
    bool attitude_seen = false;    /* 曾读到过有效姿态，用于区分“稳定中”与“失效” */
    uint16_t clear_count = 99;     /* 初始 99，首帧即清屏一次 */

    OLED_Init();
    OLED_Clear();
    OLED_vsprint(0, 0, 16, "gimbal init...");
    OLED_Refresh();

    for (;;) {
        app_attitude_t attitude = {0};
        gimbal_status_t gs = {0};

        if (app_tasks_get_attitude(&attitude)) {
            attitude_seen = true;
        }
        (void)gimbal_service_get_status(&gs);

        /* 软件 I2C 不自动清残留字符，定期整屏清除防残影。 */
        clear_count++;
        if (clear_count >= 100) {   /* 约每 20s 清屏一次 */
            OLED_Clear();
            clear_count = 0;
        }

        if (attitude_seen) {
            /* 云台状态: 目标坐标 / 偏航转速 / 俯仰转速 / 前馈+IMU */
            if (gs.target_valid) {
                OLED_vsprint(0, 0, 16, "Tgt:%3d,%3d", gs.target_x, gs.target_y);
            } else {
                OLED_vsprint(0, 0, 16, "Tgt:  LOST   ");
            }
            OLED_vsprint(0, 16, 16, "Pan:%6d", gs.pan_rpm);
            OLED_vsprint(0, 32, 16, "S:%d A:%3d.%d",
                         (int)gs.tilt_state,
                         gs.tilt_mechanical_deg10 / 10,
                         gs.tilt_mechanical_deg10 % 10);
            OLED_vsprint(0, 48, 16, "F:%d T:%5ld",
                         (int)gs.tilt_fault,
                         (long)(gs.tilt_target_deg10 / 10));
        } else {
            OLED_vsprint(0, 0, 16, "mpu init...");
            clear_count = 99;   /* 强制清屏，避免残影 */
        }

        OLED_Refresh();
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

/* 云台追踪任务: TIMER_0 10ms 通知驱动。启动阶段先执行 ID2 失能、
 * 机械角/总角双重校验和位置目标预装；握手失败时 ID2 锁存失能，
 * 但随后仍启动周期任务维持 ID1 偏航控制。 */
static void gimbal_task(void *pvParameters)
{
    (void)pvParameters;

    vTaskDelay(pdMS_TO_TICKS(100));
    (void)gimbal_service_motor_start();

    NVIC_SetPriority(TIMER_0_INST_INT_IRQN, 3);
    NVIC_ClearPendingIRQ(TIMER_0_INST_INT_IRQN);
    NVIC_EnableIRQ(TIMER_0_INST_INT_IRQN);
    DL_TimerG_startCounter(TIMER_0_INST);

    (void)ulTaskNotifyTake(pdTRUE, 0);
    TickType_t last_cycle_tick = xTaskGetTickCount();
    for (;;) {
        /* 同时检查累计通知、实际唤醒间隔和上次执行耗时，避免仅凭
         * periods>1 漏掉“阻塞超过10ms但只积累一次通知”的情况。 */
        uint32_t periods = (uint32_t)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        TickType_t cycle_start = xTaskGetTickCount();
        if ((cycle_start - last_cycle_tick) > pdMS_TO_TICKS(15)) {
            periods = 2U;
        }
        last_cycle_tick = cycle_start;

        gimbal_service_step_10ms(periods);
        if ((xTaskGetTickCount() - cycle_start) > pdMS_TO_TICKS(10)) {
            gimbal_service_control_overrun();
        }
    }
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  任务创建与启动
 * ═══════════════════════════════════════════════════════════════════════════ */
/* 初始化各 service（创建队列、PID、编码器），创建全部任务并启动调度器。 */
void app_tasks_start(void)
{
    /* service 初始化失败则死循环，不启动调度器。 */
    if (!attitude_service_init() ) {
        while (1) {}
    }
    if (!gimbal_service_init()) {
        while (1) {}
    }

    /* 任务表：优先级 数越高越优先，栈按实际占用留余量。 */
    xTaskCreate(led_task,        "LED",      128, NULL, 1, NULL);
    xTaskCreate(attitude_task,   "MPU",      512, NULL, 2,
                &g_attitude_task_handle);
    xTaskCreate(gimbal_task,     "GIMBAL",   512, NULL, 3,
                &g_gimbal_task_handle);
    xTaskCreate(oled_task,       "OLED",     512, NULL, 1, NULL);

    vTaskStartScheduler();
    while (1) {}
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  ISR 分发：只做标志检查 + 任务通知，不在 ISR 中访问 I2C 等阻塞外设。
 * ═══════════════════════════════════════════════════════════════════════════ */
/* GROUP1 复用两个中断源：右轮编码器 GPIO 双边沿 + MPU6050 INT 数据就绪。 */
void GROUP1_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    // if (encoder_right_int_is_pending()) {
    //     encoder_right_irq_handler();
    // }

    if (icm20602_int_is_pending()) {
        icm20602_int_clear();
        if (g_attitude_task_handle != NULL) {
            vTaskNotifyGiveFromISR(g_attitude_task_handle,
                                   &xHigherPriorityTaskWoken);
        }
    }

    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

/* I2C0 控制器中断: ICM20602 异步读取完成 → 通知 attitude_task 解算。
 * 实际数据处理在 i2c0_irq_handler 内 (填缓冲区 + 置完成标志),
 * 此处仅转发任务通知。 */
void I2C_0_INST_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    i2c0_irq_handler();

    if (icm20602_async_is_complete() && g_attitude_task_handle != NULL) {
        vTaskNotifyGiveFromISR(g_attitude_task_handle,
                               &xHigherPriorityTaskWoken);
    }

    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}
void TIMER_0_INST_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    switch (DL_TimerG_getPendingInterrupt(TIMER_0_INST)) {
    case DL_TIMER_IIDX_ZERO:
        /* 10ms 硬件节拍 → 通知云台任务执行控制周期 */
        if (g_gimbal_task_handle != NULL) {
            vTaskNotifyGiveFromISR(g_gimbal_task_handle,
                                   &xHigherPriorityTaskWoken);
        }
        break;
    default:
        break;
    }

    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  FreeRTOS 钩子与静态分配内存回调
 *  当前使用动态分配（configSUPPORT_STATIC_ALLOCATION=1 时仍需提供回调）。
 * ═══════════════════════════════════════════════════════════════════════════ */
/* 栈溢出钩子：死循环便于调试器捕捉。 */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    while (1) {}
}

/* 提供空闲任务 TCB 与栈内存（静态分配配置要求）。 */
void vApplicationGetIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer,
    StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize)
{
    static StaticTask_t xIdleTaskTCB;
    static StackType_t uxIdleTaskStack[configMINIMAL_STACK_SIZE];

    *ppxIdleTaskTCBBuffer = &xIdleTaskTCB;
    *ppxIdleTaskStackBuffer = uxIdleTaskStack;
    *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
}

/* 提供 FreeRTOS 定时器服务任务 TCB 与栈内存（静态分配配置要求）。 */
void vApplicationGetTimerTaskMemory(StaticTask_t **ppxTimerTaskTCBBuffer,
    StackType_t **ppxTimerTaskStackBuffer, uint32_t *pulTimerTaskStackSize)
{
    static StaticTask_t xTimerTaskTCB;
    static StackType_t uxTimerTaskStack[configTIMER_TASK_STACK_DEPTH];

    *ppxTimerTaskTCBBuffer = &xTimerTaskTCB;
    *ppxTimerTaskStackBuffer = uxTimerTaskStack;
    *pulTimerTaskStackSize = configTIMER_TASK_STACK_DEPTH;
}
