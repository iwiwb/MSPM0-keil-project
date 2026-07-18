/**
 * @file    uart2.c
 * @brief   UART2 串口模块实现 (接 F32C 云台电机总线)
 *
 * @details 仿 uart0.c 架构: 发送互斥锁 + RX 字节队列 + ISR。
 *          printf 重定向仍保留在 UART0, 本模块不做重定向。
 *          RX 队列当前仅供 F32C 反馈备用, 暂不消费。
 */
#include <FreeRTOS.h>
#include <task.h>
#include <queue.h>
#include <semphr.h>
#include "UART/uart2.h"
#include "ti_msp_dl_config.h"

/** 接收队列长度 (字节数, F32C 反馈帧最长 9 字节, 留余量) */
#define UART2_RX_QUEUE_LEN 32

static QueueHandle_t s_rx_queue = NULL;     /* RX 字节队列 (备用) */
static SemaphoreHandle_t s_tx_mutex = NULL; /* 发送互斥锁 */

void uart2_init(void)
{
    s_rx_queue = xQueueCreate(UART2_RX_QUEUE_LEN, sizeof(uint8_t));
    s_tx_mutex = xSemaphoreCreateMutex();

    /* 清空 RX FIFO 残留, 避免上电虚假字节 */
    uint8_t dummy;
    while (DL_UART_receiveDataCheck(UART_2_INST, &dummy)) {}

    /* RX 中断优先级最低, 不抢占控制中断 */
    NVIC_SetPriority(UART_2_INST_INT_IRQN, configLIBRARY_LOWEST_INTERRUPT_PRIORITY);
    DL_UART_enableInterrupt(UART_2_INST, DL_UART_INTERRUPT_RX);
    NVIC_EnableIRQ(UART_2_INST_INT_IRQN);
}

void uart2_sendBlocking(const uint8_t *buf, uint32_t len)
{
    if (buf == NULL || len == 0) {
        return;
    }

    /* 调度器启动前不加锁 (单线程), 启动后加锁防多任务交错 */
    if (s_tx_mutex != NULL && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        xSemaphoreTake(s_tx_mutex, portMAX_DELAY);
    }

    for (uint32_t i = 0; i < len; i++) {
        DL_UART_transmitDataBlocking(UART_2_INST, (uint32_t)buf[i]);
    }

    if (s_tx_mutex != NULL && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        xSemaphoreGive(s_tx_mutex);
    }
}

/* ISR: RX 字节推入队列备用 (F32C 反馈, 当前暂不解析) */
void UART2_IRQHandler(void)
{
    DL_UART_IIDX iid = DL_UART_getPendingInterrupt(UART_2_INST);
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    if (iid == DL_UART_IIDX_RX) {
        uint8_t byte = DL_UART_receiveData(UART_2_INST);
        if (s_rx_queue != NULL) {
            xQueueSendFromISR(s_rx_queue, &byte, &xHigherPriorityTaskWoken);
        }
    }

    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}
