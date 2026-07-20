/**
 * @file line_tracking_config.h
 * @brief 灰度循迹唯一参数配置入口。
 *
 * @details
 * 调整循迹速度、转向、丢线重捕或弯道策略时只修改本文件。
 * control负责使用控制参数，service只读取应用入口与安全边界参数；
 * 两层的实现文件中不再散落可调宏。
 */
#ifndef LINE_TRACKING_CONFIG_H
#define LINE_TRACKING_CONFIG_H

/* ========================================================================== */
/* 应用入口与安全边界                                                        */
/* ========================================================================== */

#define LINE_TRACKING_DEFAULT_BASE_RPM              150
#define LINE_TRACKING_MAX_BASE_RPM                  150
#define LINE_TRACKING_BRAKE_MARGIN_COUNTS           300
#define LINE_TRACKING_NO_PROGRESS_LIMIT_TICKS       100U  /* 1s @ 10ms */
#define LINE_TRACKING_MAX_RUN_TICKS                 6000U  /* 60s @ 10ms */
#define LINE_TRACKING_LOST_SEARCH_TICKS              500U  /* 5s @ 10ms */

/* ========================================================================== */
/* 灰度位置与转向PD                                                          */
/* ========================================================================== */

/* 增益存储值=实际值×1000；6/0/12对应0.006/0/0.012。 */
#define LINE_TRACKING_PID_KP_HIGH_MILLI                6
#define LINE_TRACKING_PID_KP_LOW_MILLI                 6
#define LINE_TRACKING_PID_KP_SWITCH_THRESHOLD          0
#define LINE_TRACKING_PID_KP_RELEASE_THRESHOLD         0
#define LINE_TRACKING_PID_KI_MILLI                     0
#define LINE_TRACKING_PID_KD_MILLI                    12

#define LINE_TRACKING_POSITION_WEIGHTS  {-7, -5, -3, -1, 1, 3, 5, 7}
#define LINE_TRACKING_POSITION_SCALE                1024
#define LINE_TRACKING_DEADBAND                         0
#define LINE_TRACKING_POSITION_FILTER_CUTOFF           0
#define LINE_TRACKING_POSITION_FILTER_OLD_WEIGHT       3
#define LINE_TRACKING_TURN_SLEW_UP_RPM                 0
#define LINE_TRACKING_TURN_SLEW_DOWN_RPM               0

/* turn限幅 = 启动基础速度×3/2；初始化默认值只在START前使用。 */
#define LINE_TRACKING_TURN_LIMIT_NUMERATOR             3
#define LINE_TRACKING_TURN_LIMIT_DENOMINATOR           2
#define LINE_TRACKING_TURN_LIMIT_INITIAL_RPM          25
#define LINE_TRACKING_SEARCH_DIRECTION_THRESHOLD     128

/* ========================================================================== */
/* 丢线搜索与重捕                                                            */
/* ========================================================================== */

/* 丢线最小turn按启动基础速度同比缩放：50->12、100->24、150->36。 */
#define LINE_TRACKING_LOST_SEARCH_TURN_PERCENT        24
#define LINE_TRACKING_DIRECTION_RELEASE_POSITION     800
#define LINE_TRACKING_DIRECTION_RELEASE_TICKS          5U  /* 50ms */
#define LINE_TRACKING_REACQUIRE_BLEND_STEP_RPM         3
#define LINE_TRACKING_REACQUIRE_BLEND_TICKS           20U  /* 200ms */

/* ========================================================================== */
/* 弯道基础速度与最终轮速整形                                                */
/* ========================================================================== */

/* 弯道速度先按比例计算，再受绝对上限限制。 */
#define LINE_TRACKING_CORNER_SPEED_PERCENT            50
#define LINE_TRACKING_CORNER_SPEED_MAX_RPM            30
#define LINE_TRACKING_SPEED_FULL_POSITION            800
#define LINE_TRACKING_SPEED_CORNER_POSITION         2500
#define LINE_TRACKING_CORNER_RECOVERY_TICKS           30U  /* 300ms */

#define LINE_TRACKING_BASE_ACCEL_RPM_PER_TICK           1
/* 进弯减速率同比缩放：50RPM时3，100RPM时6，150RPM时9 RPM/10ms。 */
#define LINE_TRACKING_BASE_DECEL_RPM_AT_REFERENCE       3
#define LINE_TRACKING_BASE_DECEL_REFERENCE_RPM         50

/* 最终左右轮目标只限制加速；减速、跨零回零和制动立即执行。 */
#define LINE_TRACKING_WHEEL_ACCEL_RPM_PER_TICK           2

/* ========================================================================== */
/* 参数关系检查                                                              */
/* ========================================================================== */

#if LINE_TRACKING_DEFAULT_BASE_RPM < 1 || \
    LINE_TRACKING_DEFAULT_BASE_RPM > LINE_TRACKING_MAX_BASE_RPM
#error "LINE_TRACKING_DEFAULT_BASE_RPM must be within valid base range"
#endif

#if LINE_TRACKING_CORNER_SPEED_PERCENT < 1 || \
    LINE_TRACKING_CORNER_SPEED_PERCENT > 100
#error "LINE_TRACKING_CORNER_SPEED_PERCENT must be in range 1..100"
#endif

#if LINE_TRACKING_CORNER_SPEED_MAX_RPM < 1
#error "LINE_TRACKING_CORNER_SPEED_MAX_RPM must be positive"
#endif

#if LINE_TRACKING_SPEED_FULL_POSITION >= \
    LINE_TRACKING_SPEED_CORNER_POSITION
#error "full-speed position must be smaller than corner position"
#endif

#if LINE_TRACKING_TURN_LIMIT_DENOMINATOR <= 0 || \
    LINE_TRACKING_BASE_DECEL_REFERENCE_RPM <= 0
#error "tracking ratio denominators must be positive"
#endif

#if LINE_TRACKING_LOST_SEARCH_TURN_PERCENT < 1 || \
    LINE_TRACKING_LOST_SEARCH_TURN_PERCENT > 100
#error "LINE_TRACKING_LOST_SEARCH_TURN_PERCENT must be in range 1..100"
#endif

#endif /* LINE_TRACKING_CONFIG_H */
