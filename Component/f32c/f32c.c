/**
 * @file    f32c.c
 * @brief   F32C 无刷电机串口协议驱动实现
 *
 * @details 帧组装 + BCC 校验 + UART2 发送 + 帧间间隔保证。
 *          BCC = XOR(帧头7A .. 最后一个数据字节)。
 *          帧间间隔: 调度器运行时 vTaskDelay(1ms) 让出 CPU;
 *                    启动前 (f32c_init 在 main 中调用) 用 delay_cycles busy wait。
 */
#include <FreeRTOS.h>
#include <task.h>
#include "f32c/f32c.h"
#include "UART/uart2.h"
#include "ti_msp_dl_config.h"

/* ═══════════════════════════════════════════════════════════════════════════
 *  内部: BCC 校验 + 帧发送 + 帧间隔
 * ═══════════════════════════════════════════════════════════════════════════ */

/** 计算 BCC: 对 frame[0..len-1] 逐字节 XOR (frame 含帧头 7A 到最后数据字节)。 */
static uint8_t f32c_bcc(const uint8_t *frame, uint8_t len)
{
    uint8_t bcc = 0;
    for (uint8_t i = 0; i < len; i++) {
        bcc ^= frame[i];
    }
    return bcc;
}

/** 帧间间隔保证: 调度器运行时 vTaskDelay, 启动前 busy wait ~1ms (80MHz)。 */
static void f32c_frame_gap(void)
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        vTaskDelay(pdMS_TO_TICKS(F32C_FRAME_GAP_MS));
    } else {
        /* 80MHz 下约 1ms; delay_cycles 来自 DriverLib (ti_msp_dl_config.h) */
        delay_cycles(80000);
    }
}

/** 组装并发送一帧: frame 已填好 7A..数据, data_len 为含帧头到末数据字节长度。
 *  本函数追加 BCC 与帧尾 7B, 然后发送 + 帧间隔。 */
static void f32c_send(uint8_t *frame, uint8_t data_len)
{
    uint8_t bcc = f32c_bcc(frame, data_len);
    frame[data_len] = bcc;
    frame[data_len + 1] = 0x7B;
    uart2_sendBlocking(frame, (uint32_t)(data_len + 2));
    f32c_frame_gap();
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  公开接口
 * ═══════════════════════════════════════════════════════════════════════════ */

void f32c_enable(uint8_t addr)
{
    /* 帧: 7A addr 06 BCC 7B */
    uint8_t frame[5];
    frame[0] = 0x7A;
    frame[1] = addr;
    frame[2] = F32C_FUNC_ENABLE;
    f32c_send(frame, 3);
}

void f32c_disable(uint8_t addr)
{
    uint8_t frame[5];
    frame[0] = 0x7A;
    frame[1] = addr;
    frame[2] = F32C_FUNC_DISABLE;
    f32c_send(frame, 3);
}

void f32c_set_mode(uint8_t addr, uint16_t mode)
{
    /* 帧: 7A addr 00 modeHi modeLo BCC 7B */
    uint8_t frame[7];
    frame[0] = 0x7A;
    frame[1] = addr;
    frame[2] = F32C_FUNC_MODE;
    frame[3] = (uint8_t)(mode >> 8);
    frame[4] = (uint8_t)(mode & 0xFF);
    f32c_send(frame, 5);
}

void f32c_set_speed_rpm(uint8_t addr, int16_t rpm)
{
    /* 限幅到电机范围 (有符号) */
    if (rpm > (int16_t)F32C_MAX_RPM)  rpm = (int16_t)F32C_MAX_RPM;
    if (rpm < -(int16_t)F32C_MAX_RPM) rpm = -(int16_t)F32C_MAX_RPM;

    /* 帧: 7A addr 01 rpmHi rpmLo BCC 7B ; 负数用补码 (int16→uint16 转换) */
    uint16_t urpm = (uint16_t)rpm;
    uint8_t frame[7];
    frame[0] = 0x7A;
    frame[1] = addr;
    frame[2] = F32C_FUNC_SPEED;
    frame[3] = (uint8_t)(urpm >> 8);
    frame[4] = (uint8_t)(urpm & 0xFF);
    f32c_send(frame, 5);
}

void f32c_set_accel(uint8_t addr, uint16_t accel)
{
    /* 帧: 7A addr 07 accelHi accelLo BCC 7B */
    uint8_t frame[7];
    frame[0] = 0x7A;
    frame[1] = addr;
    frame[2] = F32C_FUNC_ACCEL;
    frame[3] = (uint8_t)(accel >> 8);
    frame[4] = (uint8_t)(accel & 0xFF);
    f32c_send(frame, 5);
}

void f32c_init(void)
{
    /* 对两台电机依次: 使能 → 速度模式。
     * f32c_send 内部保证每条指令间 >=1ms 间隔。 */
    f32c_enable(F32C_PAN_ID);
    f32c_enable(F32C_TILT_ID);
    f32c_set_mode(F32C_PAN_ID, F32C_MODE_SPEED);
    f32c_set_mode(F32C_TILT_ID, F32C_MODE_SPEED);
    /* 初始静止 */
    f32c_set_speed_rpm(F32C_PAN_ID, 0);
    f32c_set_speed_rpm(F32C_TILT_ID, 0);
}
