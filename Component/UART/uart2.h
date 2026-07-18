/**
 * @file    uart2.h
 * @brief   UART2 串口模块接口 (接 F32C 云台电机总线)
 *
 * @details
 *   硬件: PA23(TX) / PA24(RX), 115200 8N1, SysConfig 名 "UART_2"。
 *   用途: F32C 无刷电机 ID 寻址总线式协议, 偏航+俯仰两台电机并联挂此总线。
 *
 *   架构 (仿 uart0):
 *   - 发送: 互斥锁保护 uart2_sendBlocking, 调度器启动前不加锁。
 *   - 接收: ISR 推入字节队列备用 (F32C 0x0E 反馈解析, 当前暂不消费)。
 *   - RX 中断优先级: 最低, 不抢占控制相关中断。
 */
#ifndef UART2_H
#define UART2_H

#include <stdint.h>

/** 初始化 UART2: 创建发送互斥锁 + RX 队列, 清 RX FIFO, 使能 RX 中断。
 *  应在 SYSCFG_DL_init() 之后、调度器启动之前调用。 */
void uart2_init(void);

/** 阻塞发送若干字节到 UART2 (线程安全, 内部加锁)。
 *  供 F32C 协议层 f32c_send 调用。 */
void uart2_sendBlocking(const uint8_t *buf, uint32_t len);

#endif /* UART2_H */
