/**
 * @file    f32c.c
 * @brief   F32C 帧编码、BCC 校验和反馈帧解析
 */
#include <FreeRTOS.h>
#include <task.h>
#include "f32c/f32c.h"
#include "UART/uart2.h"
#include "ti_msp_dl_config.h"

#define F32C_RESPONSE_LENGTH  9U

static uint8_t f32c_bcc(const uint8_t *frame, uint8_t len)
{
    uint8_t bcc = 0U;
    for (uint8_t i = 0U; i < len; i++) {
        bcc ^= frame[i];
    }
    return bcc;
}

static void f32c_frame_gap(void)
{
    /* uart2_send 已等待 TX EOT；从帧尾停止位之后再留完整 1ms 空闲。
     * 不能用 vTaskDelay(1)，因为在 tick 尾部调用时实际延时可能接近 0。 */
    delay_cycles((CPUCLK_FREQ / 1000U) * F32C_FRAME_GAP_MS);
}

/** frame 已填入帧头至数据末尾；追加 BCC/帧尾并发送。 */
static bool f32c_send(uint8_t *frame, uint8_t payload_length)
{
    frame[payload_length] = f32c_bcc(frame, payload_length);
    frame[payload_length + 1U] = 0x7BU;
    bool ok = uart2_send(frame, (uint32_t)payload_length + 2U);
    f32c_frame_gap();
    return ok;
}

bool f32c_enable(uint8_t addr)
{
    uint8_t frame[5] = {0x7AU, addr, F32C_FUNC_ENABLE, 0U, 0U};
    return f32c_send(frame, 3U);
}

bool f32c_disable(uint8_t addr)
{
    uint8_t frame[5] = {0x7AU, addr, F32C_FUNC_DISABLE, 0U, 0U};
    return f32c_send(frame, 3U);
}

bool f32c_set_mode(uint8_t addr, uint16_t mode)
{
    uint8_t frame[7];
    frame[0] = 0x7AU;
    frame[1] = addr;
    frame[2] = F32C_FUNC_MODE;
    frame[3] = (uint8_t)(mode >> 8);
    frame[4] = (uint8_t)mode;
    return f32c_send(frame, 5U);
}

bool f32c_set_speed_rpm(uint8_t addr, int16_t rpm)
{
    if (rpm > (int16_t)F32C_MAX_RPM) rpm = (int16_t)F32C_MAX_RPM;
    if (rpm < -(int16_t)F32C_MAX_RPM) rpm = -(int16_t)F32C_MAX_RPM;

    uint16_t raw = (uint16_t)rpm;
    uint8_t frame[7];
    frame[0] = 0x7AU;
    frame[1] = addr;
    frame[2] = F32C_FUNC_SPEED;
    frame[3] = (uint8_t)(raw >> 8);
    frame[4] = (uint8_t)raw;
    return f32c_send(frame, 5U);
}

bool f32c_set_accel(uint8_t addr, uint16_t accel)
{
    uint8_t frame[7];
    frame[0] = 0x7AU;
    frame[1] = addr;
    frame[2] = F32C_FUNC_ACCEL;
    frame[3] = (uint8_t)(accel >> 8);
    frame[4] = (uint8_t)accel;
    return f32c_send(frame, 5U);
}

bool f32c_set_multi_position_deg10(uint8_t addr, int32_t target_deg10)
{
    uint32_t raw = (uint32_t)target_deg10;
    uint8_t frame[9];
    frame[0] = 0x7AU;
    frame[1] = addr;
    frame[2] = F32C_FUNC_MULTI_POS;
    frame[3] = (uint8_t)(raw >> 24);
    frame[4] = (uint8_t)(raw >> 16);
    frame[5] = (uint8_t)(raw >> 8);
    frame[6] = (uint8_t)raw;
    return f32c_send(frame, 7U);
}

static bool f32c_parse_response(const uint8_t *frame, uint8_t addr,
                                uint8_t type, int32_t *value)
{
    if (frame[0] != 0x7AU || frame[1] != addr || frame[2] != type ||
        frame[8] != 0x7BU || f32c_bcc(frame, 7U) != frame[7]) {
        return false;
    }

    uint32_t raw = ((uint32_t)frame[3] << 24) |
                   ((uint32_t)frame[4] << 16) |
                   ((uint32_t)frame[5] << 8) |
                   (uint32_t)frame[6];
    *value = (int32_t)raw;
    return true;
}

bool f32c_request_feedback(uint8_t addr, uint8_t type,
                           int32_t *value, uint32_t timeout_ms)
{
    if (value == NULL ||
        (type != F32C_FEEDBACK_TOTAL &&
         type != F32C_FEEDBACK_MECHANICAL &&
         type != F32C_FEEDBACK_SPEED)) {
        return false;
    }

    uart2_flush_rx();
    uint8_t request[6];
    request[0] = 0x7AU;
    request[1] = addr;
    request[2] = F32C_FUNC_FEEDBACK;
    request[3] = type;
    if (!f32c_send(request, 4U) || uart2_rx_faulted()) {
        return false;
    }

    uint8_t frame[F32C_RESPONSE_LENGTH];
    uint8_t index = 0U;
    TickType_t start = xTaskGetTickCount();
    TickType_t timeout = pdMS_TO_TICKS(timeout_ms);
    if (timeout_ms > 0U && timeout == 0U) timeout = 1U;

    while ((xTaskGetTickCount() - start) < timeout) {
        if (uart2_rx_faulted()) {
            return false;
        }

        TickType_t elapsed = xTaskGetTickCount() - start;
        uint32_t remaining_ms = (uint32_t)(timeout - elapsed) * portTICK_PERIOD_MS;
        if (remaining_ms == 0U) remaining_ms = 1U;

        uint8_t byte;
        if (!uart2_receive_byte(&byte, remaining_ms)) {
            return false;
        }

        if (index == 0U) {
            if (byte != 0x7AU) continue;
            frame[index++] = byte;
            continue;
        }

        frame[index++] = byte;
        if (index == F32C_RESPONSE_LENGTH) {
            if (f32c_parse_response(frame, addr, type, value)) {
                return true;
            }
            index = (byte == 0x7AU) ? 1U : 0U;
            if (index == 1U) frame[0] = 0x7AU;
        }
    }
    return false;
}
