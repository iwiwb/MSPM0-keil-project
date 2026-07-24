/**
 * @file  main.c
 * @brief MSPM0G3507 FreeRTOS 八路灰度循迹 + 编码器定距工程
 */
#include "ti_msp_dl_config.h"
#include "led/led.h"
#include "led/key.h"
#include "UART/uart0.h"
#include "tb6612/tb6612.h"
#include "encoder/encoder.h"
#include "gray_sensor/gray_sensor.h"
#include "buzzer/buzzer.h"
#include "task/app_tasks.h"

static void prvSetupHardware(void)
{
    SYSCFG_DL_init();
    led_init();
    key_init();
    uart0_init();
    tb6612_init();
    encoder_init();
    gray_sensor_init();
    buzzer_init();
}

int main(void)
{
    prvSetupHardware();
    uart0_sendStr("M0 Gray Tracking Ready | OUT=PB25/A0_4 | PB21 start/stop | PA18 distance\r\n");
    app_tasks_start();
    while (1) {}
}
