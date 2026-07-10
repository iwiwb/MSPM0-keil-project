/**
 * @file    main.c
 * @brief   M0_Templant_FreeRTOS - speed-only 速度环独立测试工程
 * @note
 *   ── 硬件平台 ──
 *   主控: MSPM0G3507 @ 80MHz
 *   显示: SSD1306 OLED 128×64 (软件 I2C, PA28/PA31)
 *   驱动: TB6612 双路直流电机驱动 (PWM 20kHz, TIMG0)
 *   编码器: 双路增量式 (左硬件 QEI TIMG8, 右 GPIO 双边沿软件解码)
 *
 *   ── 软件架构 ──
 *   main.c: 硬件初始化 → 启动 FreeRTOS
 *   Component/task/app_tasks.c: 
 *     - LED 闪烁任务 (1Hz)
 *     - 速度闭环控制任务 (10ms Timer 驱动，50ms PID)
 *     - PB21 按键切换速度档位
 *     - OLED 显示速度状态
 *     - 串口 DEBUG 输出 RPM 波形
 *
 *   speed-only 分支已移除角度环 (yaw_control / yaw_loop_service /
 *   attitude_service / MPU6050)，仅保留速度环验证控制/服务分层。
 */

#include "ti_msp_dl_config.h"   /* SysConfig 自动生成的硬件配置 */
#include "led/led.h"             /* LED 指示灯 (PA22) */
#include "led/key.h"             /* 用户按键 (PB21, 内部上拉, 按下低电平) */
#include "UART/uart0.h"          /* 调试串口 (printf 重定向 + 收发双任务) */
#include "tb6612/tb6612.h"       /* TB6612 双路电机驱动 (PWM + GPIO 方向) */
#include "encoder/encoder.h"     /* 双路增量编码器 (QEI + 软件解码) */
#include "task/app_tasks.h"      /* FreeRTOS 任务创建与启动 */

static void prvSetupHardware(void)
{
    SYSCFG_DL_init();
    led_init();
    key_init();
    uart0_init();
    tb6612_init();
    encoder_init();
}

int main(void)
{
    prvSetupHardware();
    uart0_sendStr("M0 Speed-Only Closed Loop Ready | speed key | 80MHz\r\n");
    app_tasks_start();
    while (1) {}
}
