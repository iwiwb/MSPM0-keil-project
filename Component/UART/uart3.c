/**
 * @file    uart3.c
 * @brief   UART3 串口模块实现 (接 MaixCam 摄像头)
 *
 * @details ISR 状态机解析 6 字节帧 0xFE xH xL yH yL 0xFD。
 *          帧内字节可能等于 0xFE/0xFD (x,y 低字节范围 0~255), 故采用
 *          固定长度状态机 + 帧间超时同步: 距上一字节 >3ms 强制回 WAIT_HEAD,
 *          利用 MaixCam 帧率 ~30Hz (帧间隔 33ms) 远大于帧内发送 (<1ms) 的特点
 *          实现稳健同步, 丢字节后能在下一帧自动恢复。
 */
#include <FreeRTOS.h>
#include <task.h>
#include <queue.h>
#include "UART/uart3.h"
#include "ti_msp_dl_config.h"

/** 帧内字节超时阈值: 超过此时间视为帧断裂, 回 WAIT_HEAD 重新同步。
 *  MaixCam 帧内 6 字节发送 <1ms, 帧间隔 ~33ms, 取 3ms 足够区分。 */
#define UART3_FRAME_GAP_MS 3

/** 摄像头目标快照 (长度 1 覆盖写队列) */
typedef struct {
    uint16_t x;
    uint16_t y;
    bool valid;      /* 曾收到过有效帧 */
    uint32_t tick;   /* 收到帧时的 FreeRTOS tick (用于算帧龄) */
} cam_target_t;

static QueueHandle_t s_target_queue = NULL;

/* ISR 状态机变量 (volatile, ISR 上下文) */
typedef enum { WAIT_HEAD, X_HI, X_LO, Y_HI, Y_LO, TAIL } frame_state_t;
static volatile frame_state_t s_state = WAIT_HEAD;
static volatile uint8_t s_xh, s_xl, s_yh, s_yl;
static volatile uint32_t s_last_byte_tick = 0;

void uart3_init(void)
{
    s_target_queue = xQueueCreate(1, sizeof(cam_target_t));

    /* 清空 RX FIFO 残留 */
    uint8_t dummy;
    while (DL_UART_receiveDataCheck(UART_3_INST, &dummy)) {}

    /* RX 中断优先级最低, 不抢占控制中断 */
    NVIC_SetPriority(UART_3_INST_INT_IRQN, configLIBRARY_LOWEST_INTERRUPT_PRIORITY);
    DL_UART_enableInterrupt(UART_3_INST, DL_UART_INTERRUPT_RX);
    NVIC_EnableIRQ(UART_3_INST_INT_IRQN);
}

bool uart3_get_target(uint16_t *x, uint16_t *y, uint32_t *age_ms)
{
    if (s_target_queue == NULL) {
        return false;
    }

    cam_target_t snap;
    if (xQueuePeek(s_target_queue, &snap, 0) != pdPASS) {
        return false;
    }
    if (!snap.valid) {
        return false;
    }

    if (x != NULL) *x = snap.x;
    if (y != NULL) *y = snap.y;
    if (age_ms != NULL) {
        uint32_t now = (uint32_t)xTaskGetTickCount();
        *age_ms = (uint32_t)(now - snap.tick) * portTICK_PERIOD_MS;
    }
    return true;
}

/* ISR: 状态机解析帧 */
void UART3_IRQHandler(void)
{
    DL_UART_IIDX iid = DL_UART_getPendingInterrupt(UART_3_INST);
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    if (iid == DL_UART_IIDX_RX) {
        uint8_t byte = DL_UART_receiveData(UART_3_INST);
        uint32_t now = xTaskGetTickCountFromISR();

        /* 帧间超时同步: 非 WAIT_HEAD 状态下若距上一字节 >3ms, 视为帧断裂 */
        if (s_state != WAIT_HEAD) {
            uint32_t delta = (uint32_t)(now - s_last_byte_tick) * portTICK_PERIOD_MS;
            if (delta > UART3_FRAME_GAP_MS) {
                s_state = WAIT_HEAD;
            }
        }
        s_last_byte_tick = now;

        switch (s_state) {
        case WAIT_HEAD:
            if (byte == 0xFE) {
                s_state = X_HI;
            }
            break;
        case X_HI:
            s_xh = byte;
            s_state = X_LO;
            break;
        case X_LO:
            s_xl = byte;
            s_state = Y_HI;
            break;
        case Y_HI:
            s_yh = byte;
            s_state = Y_LO;
            break;
        case Y_LO:
            s_yl = byte;
            s_state = TAIL;
            break;
        case TAIL:
            if (byte == 0xFD) {
                /* 帧校验通过, 组装并覆盖写入最新目标 */
                cam_target_t t;
                t.x = (uint16_t)(((uint16_t)s_xh << 8) | s_xl);
                t.y = (uint16_t)(((uint16_t)s_yh << 8) | s_yl);
                t.valid = true;
                t.tick = now;
                if (s_target_queue != NULL) {
                    xQueueOverwriteFromISR(s_target_queue, &t,
                                           &xHigherPriorityTaskWoken);
                }
            }
            /* 无论校验是否通过, 帧结束, 回 WAIT_HEAD 等下一帧头 */
            s_state = WAIT_HEAD;
            break;
        default:
            s_state = WAIT_HEAD;
            break;
        }
    }

    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}
