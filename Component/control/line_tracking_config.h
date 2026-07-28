/**
 * @file line_tracking_config.h
 * @brief 最小灰度循迹参数。
 *
 * 日常只需要调整前五项：基础速度、Kp、Kd、差速上限和中心死区。
 * 位置权重与缩放描述传感器几何关系，通常不需要修改。
 */
#ifndef LINE_TRACKING_CONFIG_H
#define LINE_TRACKING_CONFIG_H

/* 日常调参区。 */
#define LINE_TRACKING_DEFAULT_BASE_RPM        50  /* PB21默认速度；0=禁用启动 */
#define LINE_TRACKING_PID_KP_MILLI             6  /* Kp=0.006，决定纠偏力度 */
#define LINE_TRACKING_PID_KD_MILLI            55  /* Kd=0.055，抑制位置突变 */
#define LINE_TRACKING_TURN_LIMIT_PERCENT     150  /* turn上限=base的150% */
#define LINE_TRACKING_DEADBAND                 0  /* 中心死区；0=关闭 */

/* 直角弯参数。 */
#define CORNER_ADVANCE_COUNTS               2000  /* 检测到直角后直行编码器计数 */
#define CORNER_DETECT_FRAMES                  3  /* 连续确认帧数，去抖 */
#define CORNER_TURN_TARGET_DEG10             900  /* 90° = 900个0.1° */

/* 八路传感器从左到右的位置权重和整数缩放。 */
#define LINE_TRACKING_POSITION_WEIGHTS {-7, -5, -3, -1, 1, 3, 5, 7}
#define LINE_TRACKING_POSITION_SCALE        1024

#if LINE_TRACKING_DEFAULT_BASE_RPM < 0
#error "LINE_TRACKING_DEFAULT_BASE_RPM must not be negative"
#endif

#if LINE_TRACKING_TURN_LIMIT_PERCENT <= 0
#error "LINE_TRACKING_TURN_LIMIT_PERCENT must be positive"
#endif

#endif /* LINE_TRACKING_CONFIG_H */
