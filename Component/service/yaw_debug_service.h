#ifndef YAW_DEBUG_SERVICE_H
#define YAW_DEBUG_SERVICE_H

/** 调试分支 UART 命令任务：在线调参、START/STOP/ESTOP。 */
void yaw_debug_command_task(void *pvParameters);

/** 调试分支遥测任务：每 50ms 输出一帧分层 TEL。 */
void yaw_debug_telemetry_task(void *pvParameters);

#endif /* YAW_DEBUG_SERVICE_H */
