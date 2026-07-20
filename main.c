/**
 * @file  main.c
 * @brief 灰度传感器白/黑标定固件（电机永久禁用）
 */
#include "ti_msp_dl_config.h"
#include "led/led.h"
#include "led/key.h"
#include "UART/uart0.h"
#include "gray_sensor/gray_sensor.h"
#include "task/app_tasks.h"

static void prvSetupHardware(void)
{
    SYSCFG_DL_init();
    led_init();
    key_init();
    uart0_init();
    gray_sensor_init();

    /* 标定分支禁止调用 tb6612_init()/encoder_init()，PWM计数器不启动。 */
    DL_TimerG_stopCounter(PWM_TB6612_INST);
}

int main(void)
{
    prvSetupHardware();
    uart0_sendStr("Gray calibration | OUT=PB25 | AD0/1/2=PB0/PB1/PB10 | motor disabled\r\n");
    app_tasks_start();
    while (1) {}
}
