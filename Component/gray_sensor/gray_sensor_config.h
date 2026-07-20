#ifndef GRAY_SENSOR_CONFIG_H
#define GRAY_SENSOR_CONFIG_H

/* 传感器固定配置：无 MCU 基础款，黑线白底。 */
#define GRAY_SENSOR_CHANNEL_COUNT             8U
#define GRAY_SENSOR_ADC_FULL_SCALE            4095U
#define GRAY_SENSOR_ADC_SAMPLES_PER_CHANNEL   8U
#define GRAY_SENSOR_ADDRESS_SETTLE_US         10U
#define GRAY_SENSOR_ADC_TIMEOUT_US            100U
#define GRAY_SENSOR_MIN_CALIBRATION_SPAN       100U

/* 新循迹模块的无滞回判线阈值；标定质量校验与生产循迹必须保持一致。 */
#define GRAY_SENSOR_LINE_STRONG_MIN           1000U
#define GRAY_SENSOR_LINE_STRONG_CHANNEL_MAX      4U

/* 传感器倒装后设为 1，使数组下标仍保持“左到右”。 */
#define GRAY_SENSOR_REVERSE_ORDER              0

/* 完成实车白/黑各200帧标定并替换下方数组后，必须手动改为 1。 */
#define GRAY_SENSOR_CALIBRATION_READY          0

/*
 * 临时值仅用于编译和台架通路验证。完成 gray-sensor-calibration 分支
 * 的白/黑各 200 帧标定后，必须用串口输出结果替换这里的数组。
 */
#define GRAY_SENSOR_WHITE_VALUES \
    {1800U, 1800U, 1800U, 1800U, 1800U, 1800U, 1800U, 1800U}
#define GRAY_SENSOR_BLACK_VALUES \
    { 300U,  300U,  300U,  300U,  300U,  300U,  300U,  300U}

#endif /* GRAY_SENSOR_CONFIG_H */
