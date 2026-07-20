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

/* PB21默认直线速度；提高前应同时验证弯速上限、丢线turn和制动距离。 */
#define LINE_TRACKING_DEFAULT_BASE_RPM              150
/* service公开START接口允许的硬上限，防止错误参数直接产生危险目标。 */
#define LINE_TRACKING_MAX_BASE_RPM                  150
/* 定距提前制动量，单位为左右编码器累计计数的平均值，不是毫米。 */
#define LINE_TRACKING_BRAKE_MARGIN_COUNTS           300
/* 安全超时均以10ms控制周期计数；触发后由service执行故障停车。 */
#define LINE_TRACKING_NO_PROGRESS_LIMIT_TICKS       100U  /* 1s无进度 */
#define LINE_TRACKING_MAX_RUN_TICKS                 6000U  /* 单次最长60s */
#define LINE_TRACKING_LOST_SEARCH_TICKS              500U  /* 最多搜索5s */

/* ========================================================================== */
/* 灰度位置与转向PD                                                          */
/* ========================================================================== */

/*
 * 增益存储值=实际值×1000；6/0/12对应0.006/0/0.012。
 * Kp提高会更快纠偏但更易摆动，Kd提高会抑制变化但过大会放大采样跳变。
 * SWITCH=0表示不做高低Kp切换，始终使用KP_HIGH；恢复分支保留供实验。
 */
#define LINE_TRACKING_PID_KP_HIGH_MILLI                6
#define LINE_TRACKING_PID_KP_LOW_MILLI                 6
#define LINE_TRACKING_PID_KP_SWITCH_THRESHOLD          0
#define LINE_TRACKING_PID_KP_RELEASE_THRESHOLD         0
#define LINE_TRACKING_PID_KI_MILLI                     0
#define LINE_TRACKING_PID_KD_MILLI                    12

/* 八路从左到右的空间权重；位置结果约为±7×POSITION_SCALE。 */
#define LINE_TRACKING_POSITION_WEIGHTS  {-7, -5, -3, -1, 1, 3, 5, 7}
#define LINE_TRACKING_POSITION_SCALE                1024
/* 以下值为0时对应功能关闭，保持已实测稳定的原始PD即时响应。 */
#define LINE_TRACKING_DEADBAND                         0  /* 0=无中心死区 */
#define LINE_TRACKING_POSITION_FILTER_CUTOFF           0  /* 0=无位置低通 */
#define LINE_TRACKING_POSITION_FILTER_OLD_WEIGHT       3  /* 启用时旧值权重 */
#define LINE_TRACKING_TURN_SLEW_UP_RPM                 0  /* 0=turn增大不限速 */
#define LINE_TRACKING_TURN_SLEW_DOWN_RPM               0  /* 0=turn回零/反向不限速 */

/* turn限幅=启动基础速度×3/2；150RPM时允许±225RPM差速请求。 */
#define LINE_TRACKING_TURN_LIMIT_NUMERATOR             3
#define LINE_TRACKING_TURN_LIMIT_DENOMINATOR           2
/* START前的防御性初值；每次START都会按基础速度重新设置。 */
#define LINE_TRACKING_TURN_LIMIT_INITIAL_RPM          25
/* 只有位置绝对值超过该值才更新丢线搜索方向，过滤中心附近符号抖动。 */
#define LINE_TRACKING_SEARCH_DIRECTION_THRESHOLD     128

/* ========================================================================== */
/* 丢线搜索与重捕                                                            */
/* ========================================================================== */

/*
 * 丢线最小turn按启动基础速度同比缩放：50->12、100->24、150->36。
 * 比例太小会近似直行冲出弯道；太大则可能在错误方向上快速旋转。
 */
#define LINE_TRACKING_LOST_SEARCH_TURN_PERCENT        24
/* 回到中心区或稳定越过中心并连续满足TICKS周期后，才解除方向锁存。 */
#define LINE_TRACKING_DIRECTION_RELEASE_POSITION     800
#define LINE_TRACKING_DIRECTION_RELEASE_TICKS          5U  /* 50ms */
/* 重捕窗口内turn每10ms最多改变STEP，避免边缘碰线后差速突变。 */
#define LINE_TRACKING_REACQUIRE_BLEND_STEP_RPM         3
#define LINE_TRACKING_REACQUIRE_BLEND_TICKS           20U  /* 200ms */

/* ========================================================================== */
/* 弯道基础速度与最终轮速整形                                                */
/* ========================================================================== */

/*
 * 弯道速度=min(基础速度×比例, 绝对上限)。提高任一值都会更快过弯，
 * 但会增大离心和冲线风险；当前150RPM直线在深弯仍限制为30RPM。
 */
#define LINE_TRACKING_CORNER_SPEED_PERCENT            50
#define LINE_TRACKING_CORNER_SPEED_MAX_RPM            30
/* |position|从FULL到CORNER之间对基础速度做线性插值。 */
#define LINE_TRACKING_SPEED_FULL_POSITION            800
#define LINE_TRACKING_SPEED_CORNER_POSITION         2500
/* 深弯或丢线重捕后继续保持弯速，防止刚碰线便立刻加速。 */
#define LINE_TRACKING_CORNER_RECOVERY_TICKS           30U  /* 300ms */

/* 出弯恢复故意较慢；数值越大，恢复直线速度越快但冲击越明显。 */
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
