#ifndef GYRO_DEBUG_SERVICE_H
#define GYRO_DEBUG_SERVICE_H

/** 调试分支 UART 命令任务：滤波 A/B、统计复位及安全控制。 */
void gyro_debug_command_task(void *pvParameters);

/** 调试分支遥测任务：低频输出 ICM20602 原始量与解算中间量。 */
void gyro_debug_telemetry_task(void *pvParameters);

#endif /* GYRO_DEBUG_SERVICE_H */
