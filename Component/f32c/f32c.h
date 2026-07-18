/**
 * @file    f32c.h
 * @brief   F32C 无刷电机串口协议接口
 */
#ifndef F32C_H
#define F32C_H

#include <stdint.h>
#include <stdbool.h>

#define F32C_PAN_ID             1U
#define F32C_TILT_ID            2U
#define F32C_MAX_RPM            1000
#define F32C_FRAME_GAP_MS       1U

#define F32C_MODE_SPEED         0x0000U
#define F32C_MODE_MULTI_T       0x0001U
#define F32C_MODE_SINGLE_T      0x0002U
#define F32C_MODE_MULTI         0x0003U
#define F32C_MODE_SINGLE        0x0004U

#define F32C_FUNC_MODE          0x00U
#define F32C_FUNC_SPEED         0x01U
#define F32C_FUNC_MULTI_POS     0x02U
#define F32C_FUNC_SINGLE_POS    0x03U
#define F32C_FUNC_DISABLE       0x05U
#define F32C_FUNC_ENABLE        0x06U
#define F32C_FUNC_ACCEL         0x07U
#define F32C_FUNC_FEEDBACK      0x0EU

#define F32C_FEEDBACK_SPEED     0x00U
#define F32C_FEEDBACK_TOTAL     0x01U
#define F32C_FEEDBACK_MECHANICAL 0x02U

bool f32c_enable(uint8_t addr);
bool f32c_disable(uint8_t addr);
bool f32c_set_mode(uint8_t addr, uint16_t mode);
bool f32c_set_speed_rpm(uint8_t addr, int16_t rpm);
bool f32c_set_accel(uint8_t addr, uint16_t accel);

/** 设置多圈绝对目标，单位 0.1°，有符号 32 位。 */
bool f32c_set_multi_position_deg10(uint8_t addr, int32_t target_deg10);

/** 请求一项反馈并等待匹配的 9 字节响应。
 *  total 返回有符号 32 位 0.1°；mechanical 返回 0..3599。 */
bool f32c_request_feedback(uint8_t addr, uint8_t type,
                           int32_t *value, uint32_t timeout_ms);

#endif /* F32C_H */
