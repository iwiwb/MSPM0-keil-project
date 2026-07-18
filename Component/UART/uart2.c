/**
 * @file    uart2.c
 * @brief   UART2 原始字节收发实现（F32C 共享总线）
 *
 * @details 发送不用 DL_UART_transmitDataBlocking()：MSPM0 UART 的 BUSY 同时
 *          包含 RX 活动，对端未上电或 RX 被拉低时等待 BUSY 会永久阻塞。
 */
#include <FreeRTOS.h>
#include <task.h>
#include <queue.h>
#include <semphr.h>
#include "UART/uart2.h"
#include "ti_msp_dl_config.h"

#define UART2_TX_TIMEOUT_MS       3U
#define UART2_TX_BOOT_WAIT_LOOPS  200000U
#define UART2_RX_QUEUE_LENGTH     32U

#define UART2_ERROR_INTERRUPTS \
    (DL_UART_INTERRUPT_OVERRUN_ERROR | DL_UART_INTERRUPT_BREAK_ERROR | \
     DL_UART_INTERRUPT_PARITY_ERROR | DL_UART_INTERRUPT_FRAMING_ERROR | \
     DL_UART_INTERRUPT_NOISE_ERROR)

static SemaphoreHandle_t s_tx_mutex = NULL;
static QueueHandle_t s_rx_queue = NULL;
static volatile bool s_rx_fault = false;
static bool s_rx_started = false;

void uart2_init(void)
{
    s_tx_mutex = xSemaphoreCreateMutex();
    s_rx_queue = xQueueCreate(UART2_RX_QUEUE_LENGTH, sizeof(uint8_t));

    uint8_t dummy;
    while (DL_UART_receiveDataCheck(UART_2_INST, &dummy)) {}
}

bool uart2_start_rx(void)
{
    if (s_rx_queue == NULL || s_tx_mutex == NULL ||
        xTaskGetSchedulerState() != taskSCHEDULER_RUNNING) {
        return false;
    }

    /* SysConfig 当前为非 FIFO；若以后配置被改为 FIFO，拒绝启动而不是
     * 在 UART 已启用且 RX 可能忙时动态修改 CTL0。 */
    if (DL_UART_isFIFOsEnabled(UART_2_INST)) {
        return false;
    }

    uart2_clear_rx_fault();
    uart2_flush_rx();
    DL_UART_clearInterruptStatus(UART_2_INST,
                                 DL_UART_INTERRUPT_RX | UART2_ERROR_INTERRUPTS);
    NVIC_SetPriority(UART_2_INST_INT_IRQN,
                     configLIBRARY_LOWEST_INTERRUPT_PRIORITY);
    NVIC_ClearPendingIRQ(UART_2_INST_INT_IRQN);
    DL_UART_enableInterrupt(UART_2_INST,
                            DL_UART_INTERRUPT_RX | UART2_ERROR_INTERRUPTS);
    s_rx_started = true;
    NVIC_EnableIRQ(UART_2_INST_INT_IRQN);
    return true;
}

void uart2_flush_rx(void)
{
    /* 屏蔽 UART2 IRQ 后一次性清软件队列、硬件缓冲和 RX pending，避免
     * ISR 在两次清理之间把旧响应重新塞回队列。 */
    if (s_rx_started) {
        NVIC_DisableIRQ(UART_2_INST_INT_IRQN);
    }
    if (s_rx_queue != NULL &&
        xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        (void)xQueueReset(s_rx_queue);
    }

    uint8_t dummy;
    while (DL_UART_receiveDataCheck(UART_2_INST, &dummy)) {}
    DL_UART_clearInterruptStatus(UART_2_INST, DL_UART_INTERRUPT_RX);
    NVIC_ClearPendingIRQ(UART_2_INST_INT_IRQN);
    if (s_rx_started) {
        NVIC_EnableIRQ(UART_2_INST_INT_IRQN);
    }
}

void uart2_clear_rx_fault(void)
{
    taskENTER_CRITICAL();
    s_rx_fault = false;
    taskEXIT_CRITICAL();
}

bool uart2_rx_faulted(void)
{
    return s_rx_fault;
}

bool uart2_receive_byte(uint8_t *byte, uint32_t timeout_ms)
{
    if (byte == NULL || s_rx_queue == NULL ||
        xTaskGetSchedulerState() != taskSCHEDULER_RUNNING) {
        return false;
    }

    TickType_t timeout = pdMS_TO_TICKS(timeout_ms);
    if (timeout_ms > 0U && timeout == 0U) {
        timeout = 1U;
    }
    return xQueueReceive(s_rx_queue, byte, timeout) == pdPASS;
}

static bool uart2_wait_eot(bool scheduler_running)
{
    if (scheduler_running) {
        TickType_t start = xTaskGetTickCount();
        while (DL_UART_getRawInterruptStatus(
                   UART_2_INST, DL_UART_INTERRUPT_EOT_DONE) == 0U) {
            if ((xTaskGetTickCount() - start) >=
                pdMS_TO_TICKS(UART2_TX_TIMEOUT_MS)) {
                return false;
            }
            taskYIELD();
        }
    } else {
        uint32_t loops = UART2_TX_BOOT_WAIT_LOOPS;
        while (DL_UART_getRawInterruptStatus(
                   UART_2_INST, DL_UART_INTERRUPT_EOT_DONE) == 0U &&
               loops > 0U) {
            loops--;
        }
        if (loops == 0U) return false;
    }
    DL_UART_clearInterruptStatus(UART_2_INST, DL_UART_INTERRUPT_EOT_DONE);
    return true;
}

bool uart2_send(const uint8_t *buf, uint32_t len)
{
    if (buf == NULL || len == 0U) {
        return false;
    }

    bool scheduler_running =
        (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING);
    if (scheduler_running && s_tx_mutex != NULL) {
        if (xSemaphoreTake(s_tx_mutex, pdMS_TO_TICKS(UART2_TX_TIMEOUT_MS)) != pdPASS) {
            return false;
        }
    }

    bool ok = true;
    for (uint32_t i = 0; i < len; i++) {
        if (scheduler_running) {
            TickType_t start = xTaskGetTickCount();
            while (DL_UART_isTXFIFOFull(UART_2_INST)) {
                if ((xTaskGetTickCount() - start) >=
                    pdMS_TO_TICKS(UART2_TX_TIMEOUT_MS)) {
                    ok = false;
                    break;
                }
                taskYIELD();
            }
        } else {
            uint32_t loops = UART2_TX_BOOT_WAIT_LOOPS;
            while (DL_UART_isTXFIFOFull(UART_2_INST) && loops > 0U) {
                loops--;
            }
            if (loops == 0U) {
                ok = false;
            }
        }

        if (!ok) {
            break;
        }
        DL_UART_transmitData(UART_2_INST, buf[i]);
    }

    /* 清掉旧 EOT 后等待最后一个字节的停止位真正离开移位器。EOT 只描述
     * TX，不受 RX 低电平导致的全局 BUSY 影响。 */
    if (ok) {
        DL_UART_clearInterruptStatus(UART_2_INST,
                                     DL_UART_INTERRUPT_EOT_DONE);
        ok = uart2_wait_eot(scheduler_running);
    }

    if (scheduler_running && s_tx_mutex != NULL) {
        xSemaphoreGive(s_tx_mutex);
    }
    return ok;
}

void UART2_IRQHandler(void)
{
    BaseType_t higher_priority_woken = pdFALSE;

    /* 有界循环：一次进入 ISR 时处理所有已挂起来源。 */
    for (uint32_t guard = 0; guard < 16U; guard++) {
        DL_UART_IIDX iid = DL_UART_getPendingInterrupt(UART_2_INST);
        if (iid == DL_UART_IIDX_NO_INTERRUPT) {
            break;
        }

        if (iid == DL_UART_IIDX_RX) {
            uint8_t byte;
            while (DL_UART_receiveDataCheck(UART_2_INST, &byte)) {
                if (s_rx_queue == NULL ||
                    xQueueSendFromISR(s_rx_queue, &byte,
                                      &higher_priority_woken) != pdPASS) {
                    s_rx_fault = true;
                }
            }
        } else if (iid == DL_UART_IIDX_OVERRUN_ERROR ||
                   iid == DL_UART_IIDX_BREAK_ERROR ||
                   iid == DL_UART_IIDX_PARITY_ERROR ||
                   iid == DL_UART_IIDX_FRAMING_ERROR ||
                   iid == DL_UART_IIDX_NOISE_ERROR) {
            s_rx_fault = true;
            DL_UART_clearInterruptStatus(UART_2_INST,
                                          UART2_ERROR_INTERRUPTS);
        }
    }

    portYIELD_FROM_ISR(higher_priority_woken);
}
