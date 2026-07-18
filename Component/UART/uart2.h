/**
 * @file    uart2.h
 * @brief   UART2 原始字节收发接口（F32C 共享总线）
 *
 * @details 硬件 PA23(TX)/PA24(RX)，115200 8N1。UART 层只负责有界发送、
 *          RX 字节队列和硬件错误锁存；F32C 帧解析位于协议层。
 */
#ifndef UART2_H
#define UART2_H

#include <stdint.h>
#include <stdbool.h>

/** 创建发送互斥锁和 RX 队列；在 SYSCFG_DL_init() 后调用。 */
void uart2_init(void);

/** 调度器启动后开启 RX/错误中断并清空旧数据。 */
bool uart2_start_rx(void);

/** 清空软件 RX 队列和硬件 RX 缓冲，不清除错误锁存。 */
void uart2_flush_rx(void);

/** 清除 RX 错误锁存；仅允许在电机安全启动握手前调用。 */
void uart2_clear_rx_fault(void);

/** 是否发生过 UART 硬件错误或 RX 队列溢出。 */
bool uart2_rx_faulted(void);

/** 从 RX 队列读取一个字节。 */
bool uart2_receive_byte(uint8_t *byte, uint32_t timeout_ms);

/** 有界发送；只等待 TX FIFO 空位，不等待会受 RX 影响的全局 BUSY。 */
bool uart2_send(const uint8_t *buf, uint32_t len);

#endif /* UART2_H */
