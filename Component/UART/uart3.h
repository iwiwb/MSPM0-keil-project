/**
 * @file    uart3.h
 * @brief   UART3 串口模块接口 (接 MaixCam 摄像头, 接收目标中心坐标)
 *
 * @details
 *   硬件: PB2(TX) / PB3(RX), 115200 8N1, SysConfig 名 "UART_3"。
 *   帧格式 (MaixCam main.py): 0xFE + xH + xL + yH + yL + 0xFD
 *     x,y 为 uint16 大端, 范围 320×240, 画面中心 (160, 120)。
 *
 *   ISR 状态机解析帧, 校验通过后覆盖写入最新目标队列;
 *   外部用 uart3_get_target() peek 最新坐标 + 帧龄 (判丢失)。
 */
#ifndef UART3_H
#define UART3_H

#include <stdint.h>
#include <stdbool.h>

/** 初始化 UART3: 创建目标坐标队列, 使能 RX 中断。
 *  应在 SYSCFG_DL_init() 之后、调度器启动之前调用。 */
void uart3_init(void);

/** 读取最新摄像头目标坐标与帧龄。
 *  @param x, y      输出像素坐标 (0~319 / 0~239)
 *  @param age_ms    输出距上一帧的时间 (ms); 超过阈值视为目标丢失
 *  @return true=曾收到过至少一帧有效坐标; false=从未收到 */
bool uart3_get_target(uint16_t *x, uint16_t *y, uint32_t *age_ms);

#endif /* UART3_H */
