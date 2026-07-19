#ifndef GRAY_SENSOR_H
#define GRAY_SENSOR_H

#include <stdbool.h>
#include <stdint.h>
#include "gray_sensor/gray_sensor_config.h"

typedef struct {
    uint16_t raw[GRAY_SENSOR_CHANNEL_COUNT];
    uint16_t normalized[GRAY_SENSOR_CHANNEL_COUNT];
    uint8_t digital_mask;        /* 1=白底，0=黑线，中间滞回区保持上次状态 */
    uint8_t valid_mask;          /* 对应位为 1 表示该通道黑白标定跨度有效 */
    bool adc_ok;
} gray_sensor_data_t;

/** 初始化地址输出和数字滞回状态。须在 SYSCFG_DL_init() 后调用。 */
void gray_sensor_init(void);

/** 仅扫描八路原始 ADC 值；任一通道超时则返回 false。 */
bool gray_sensor_scan_raw(uint16_t raw[GRAY_SENSOR_CHANNEL_COUNT]);

/**
 * 使用指定逐路白/黑标定值做归一化和滞回二值化。
 * previous_digital_mask 用于中间滞回区保持状态。
 */
bool gray_sensor_process(const uint16_t raw[GRAY_SENSOR_CHANNEL_COUNT],
                         const uint16_t white[GRAY_SENSOR_CHANNEL_COUNT],
                         const uint16_t black[GRAY_SENSOR_CHANNEL_COUNT],
                         uint8_t previous_digital_mask,
                         gray_sensor_data_t *out);

/** 使用 gray_sensor_config.h 中固化的标定值完成一次扫描和处理。 */
bool gray_sensor_read(gray_sensor_data_t *out);

/** 获取当前固化的白/黑标定数组。 */
const uint16_t *gray_sensor_default_white(void);
const uint16_t *gray_sensor_default_black(void);

#endif /* GRAY_SENSOR_H */
