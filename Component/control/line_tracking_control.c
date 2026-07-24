/**
 * @file line_tracking_control.c
 * @brief 八路灰度循迹纯控制算法。
 *
 * @details
 * 本文件不依赖FreeRTOS、编码器、电机或速度服务。一次update完成：
 * 灰度判线、转向PD、丢线重捕、弯道基础速度、左右轮合成和轮速整形。
 * 所有可调参数集中在line_tracking_config.h。
 */
#include "control/line_tracking_control.h"
#include "control/line_tracking_config.h"
#include "buzzer/buzzer.h"
#include "common/util.h"
#include <stddef.h>
#include <string.h>

/* ========================================================================== */
/* 灰度帧分析：无状态，可同时供运行控制和停止态预览使用                       */
/* ========================================================================== */

/**
 * 八路空间权重，从左到右依次为 -7,-5,-3,-1,1,3,5,7。
 * 数组下标必须与 gray_sensor_scan_raw 的 AD0~AD2 扫描顺序一致
 * （REVERSE_ORDER=0 时 [0]=CH1=最左通道，[7]=CH8=最右通道）。
 * 权重的最大绝对值(7)乘以 POSITION_SCALE(1024) 决定了位置的量程：
 *   理论范围 = +/-7 * 1024 = +/-7168
 *   实际运行中多路同时有强度，position 通常在 +/-5000~6000 左右。
 */
static const int8_t g_line_weights[GRAY_SENSOR_CHANNEL_COUNT] =
    LINE_TRACKING_POSITION_WEIGHTS;

/**
 * @brief 从归一化灰度帧提取黑色强度、有效线标志和加权位置。
 * @param sensor 输入灰度帧；要求ADC成功且八路标定均有效
 * @param out    输出统计字段；调用者必须提前清零
 * @return true=传感器帧结构有效；false=ADC或标定掩码无效
 *
 * @details 本函数是灰度数据进入控制算法的入口，完成三件事：
 *
 * 1. 黑色强度计算（逐路）
 *    strength = 4095 - normalized
 *    归一化后 0=纯黑/4095=纯白，取反后 strength 越大表示黑色越深。
 *    同时统计：
 *    - line_strength:        8 路强度总和（整体黑度参考）
 *    - line_peak_strength:   单路最大强度（最黑那路有多黑）
 *    - strong_channel_count: 强度>=1000 的路数（压在黑线上的通道数）
 *
 * 2. 判线（line_detected）
 *    strong_channel_count:
 *      1~4 路 = 正常黑线（线宽在 1~4 个传感器宽度内）
 *      0 路   = 全白（丢线，无黑线可见）
 *      5~8 路 = 黑区过宽/阴影/十字路口（也按丢线处理）
 *
 * 3. 加权位置（position）
 *    position = sum(strength[i] * weight[i] * 1024) / sum(strength[i])
 *    本质是各路黑色强度的加权平均，权重按空间位置排列。
 *    结果左负右正，约 +/-7168，0 表示线在传感器正下方中心。
 *    只在 line_detected=true 时才计算 position（丢线时保持上次值）。
 *
 * @note 本函数无状态，可同时供运行态 update 和停止态 preview 使用。
 */
static bool analyze_sensor(const gray_sensor_data_t *sensor,
                           line_tracking_output_t *out)
{
    int64_t weighted_sum = 0;
    uint32_t strength_sum = 0U;

    /* 前置检查：ADC 成功 + 8 路标定全有效，否则直接判定传感器无效 */
    if (sensor == NULL || !sensor->adc_ok ||
        sensor->valid_mask != 0xFFU) {
        return false;
    }
    out->sensor_valid = true;

    /* 逐路计算黑色强度并累计加权位置 */
    for (uint8_t channel = 0U;
         channel < GRAY_SENSOR_CHANNEL_COUNT;
         channel++) {
        /* strength = 4095 - normalized：取反使黑色越深数值越大
         * 例：normalized=0(纯黑) -> strength=4095
         *     normalized=4095(纯白) -> strength=0 */
        uint32_t strength = GRAY_SENSOR_ADC_FULL_SCALE -
                            sensor->normalized[channel];
        strength_sum += strength;

        /* 记录单路最大强度（最黑那路，用于诊断线质量） */
        if (strength > out->line_peak_strength) {
            out->line_peak_strength = (uint16_t)strength;
        }

        /* 强度>=1000 算“明确压在黑线上”，计入强黑通道数 */
        if (strength >= GRAY_SENSOR_LINE_STRONG_MIN) {
            out->strong_channel_count++;
        }

        /* 加权累加：strength * 空间权重 * 1024(放大因子)
         * 权重从左到右: -7,-5,-3,-1,1,3,5,7
         * 左侧通道权重为负，右侧为正，使 position 左负右正 */
        weighted_sum += (int64_t)strength * g_line_weights[channel] *
                        LINE_TRACKING_POSITION_SCALE;
    }
    out->line_strength = strength_sum;

    /* 判线：1~4 路强黑 = 正常线，0 路或 5~8 路均为丢线
     * 0 路 = 全白（无黑线）；5~8 路 = 黑区过宽/阴影/十字路口 */
    out->line_detected = out->strong_channel_count > 0U &&
        out->strong_channel_count <= GRAY_SENSOR_LINE_STRONG_CHANNEL_MAX;
    if (out->line_detected) {
        /* position = 加权和 / 总强度 = 黑色强度的加权平均位置
         * 例：只有最右通道纯黑 -> (4095*7*1024)/4095 = 7168
         *     只有最左通道纯黑 -> (4095*(-7)*1024)/4095 = -7168
         *     多路有强度时 position 在两者之间，0 = 线在正中心 */
        out->position = (int32_t)(weighted_sum / strength_sum);
    }
    return true;
}

/* ========================================================================== */
/* 生命周期：init只调用一次，start/reset对应每次运行的开始和结束             */
/* ========================================================================== */

void line_tracking_control_init(line_tracking_control_t *ctx)
{
    if (ctx == NULL) {
        return;
    }

    memset(ctx, 0, sizeof(*ctx));
    pid_pos_init(&ctx->steering_pid,
                 LINE_TRACKING_PID_KP_HIGH_MILLI,
                 LINE_TRACKING_PID_KI_MILLI,
                 LINE_TRACKING_PID_KD_MILLI,
                 -LINE_TRACKING_TURN_LIMIT_INITIAL_RPM,
                 LINE_TRACKING_TURN_LIMIT_INITIAL_RPM);
    line_tracking_control_reset(ctx);
}

void line_tracking_control_reset(line_tracking_control_t *ctx)
{
    if (ctx == NULL) {
        return;
    }

    ctx->requested_base_rpm = 0;
    ctx->current_base_rpm = 0;
    ctx->filtered_position = 0;
    ctx->last_position = 0;
    ctx->last_turn = 0;
    ctx->last_left_target_rpm = 0;
    ctx->last_right_target_rpm = 0;
    ctx->lost_ticks = 0U;
    ctx->corner_recovery_ticks = 0U;
    ctx->reacquire_blend_ticks = 0U;
    ctx->release_stable_ticks = 0U;
    ctx->search_direction = 0;
    ctx->corner_turn_sign = 0;
    ctx->kp_high_active = false;
    ctx->steering_line_was_lost = false;
    ctx->motion_line_was_lost = false;
    ctx->corner_direction_locked = false;
    ctx->line_ever_detected = false;
    pid_pos_reset(&ctx->steering_pid);
}

void line_tracking_control_start(line_tracking_control_t *ctx,
                                 int32_t base_rpm)
{
    if (ctx == NULL || base_rpm <= 0) {
        return;
    }

    line_tracking_control_reset(ctx);
    ctx->requested_base_rpm = base_rpm;
    ctx->current_base_rpm = base_rpm;

    int32_t limit =
        (base_rpm * LINE_TRACKING_TURN_LIMIT_NUMERATOR) /
        LINE_TRACKING_TURN_LIMIT_DENOMINATOR;
    pid_pos_set_output_limit(&ctx->steering_pid, -limit, limit);
}

/* ========================================================================== */
/* 转向控制：有效线PD、丢线方向锁存和重捕平滑                               */
/* ========================================================================== */

/** 按启动基础速度百分比计算丢线最小turn；+99实现正整数向上取整。 */
static int32_t lost_search_min_turn(const line_tracking_control_t *ctx)
{
    int32_t min_turn =
        (ctx->requested_base_rpm *
         LINE_TRACKING_LOST_SEARCH_TURN_PERCENT + 99) / 100;
    return (min_turn < 1) ? 1 : min_turn;
}

/** 将turn向请求值靠近，单周期变化不超过max_step。 */
static int32_t approach_turn(int32_t current,
                             int32_t requested,
                             int32_t max_step)
{
    int32_t delta = requested - current;
    if (delta > max_step) {
        return current + max_step;
    }
    if (delta < -max_step) {
        return current - max_step;
    }
    return requested;
}

/**
 * @brief 应用通用turn slew：增大和回零/反向可使用不同步长。
 * @note 对应配置为0时直接透传；当前实车参数关闭此层，只在重捕窗口
 * 使用独立的approach_turn，避免多层滤波叠加相位滞后。
 */
static int32_t apply_turn_slew(const line_tracking_control_t *ctx,
                               int32_t requested)
{
    int32_t current = ctx->last_turn;
    int32_t current_abs = (current < 0) ? -current : current;
    int32_t requested_abs = (requested < 0) ? -requested : requested;
    bool same_direction = current == 0 || requested == 0 ||
                          ((current < 0) == (requested < 0));
    bool magnitude_increasing = same_direction &&
                                requested_abs > current_abs;
    int32_t slew = magnitude_increasing ?
        LINE_TRACKING_TURN_SLEW_UP_RPM :
        LINE_TRACKING_TURN_SLEW_DOWN_RPM;

    if (slew <= 0) {
        return requested;
    }
    return approach_turn(current, requested, slew);
}

/**
 * @brief 处理有效黑线帧。
 * @details 依次更新位置滤波、出弯方向解锁、PD请求和重捕turn平滑。
 * out->position/analyze统计字段已由analyze_sensor填写。
 */
static void update_detected_line(line_tracking_control_t *ctx,
                                 line_tracking_output_t *out)
{
    int32_t position = out->position;
    int32_t abs_position = (position < 0) ? -position : position;

    ctx->lost_ticks = 0U;
    ctx->last_position = position;
    ctx->line_ever_detected = true;

    /* 位置低通只作用于配置范围内的小偏差；0表示完全关闭。 */
    if (LINE_TRACKING_POSITION_FILTER_CUTOFF > 0 &&
        abs_position < LINE_TRACKING_POSITION_FILTER_CUTOFF) {
        ctx->filtered_position =
            (ctx->filtered_position *
             LINE_TRACKING_POSITION_FILTER_OLD_WEIGHT + position) /
            (LINE_TRACKING_POSITION_FILTER_OLD_WEIGHT + 1);
    } else {
        ctx->filtered_position = position;
    }
    int32_t control_position = ctx->filtered_position;

    /* 连续50ms居中或越过中心才解除丢线方向锁存。 */
    if (ctx->corner_direction_locked) {
        bool crossed_center = position != 0 &&
            ((position < 0) == (ctx->corner_turn_sign < 0));
        if (abs_position <= LINE_TRACKING_DIRECTION_RELEASE_POSITION ||
            crossed_center) {
            if (ctx->release_stable_ticks <
                LINE_TRACKING_DIRECTION_RELEASE_TICKS) {
                ctx->release_stable_ticks++;
            }
        } else {
            ctx->release_stable_ticks = 0U;
        }
        if (ctx->release_stable_ticks >=
            LINE_TRACKING_DIRECTION_RELEASE_TICKS) {
            ctx->corner_direction_locked = false;
            ctx->corner_turn_sign = 0;
            ctx->release_stable_ticks = 0U;
        }
    }

    /* 锁存解除后才允许更新下一次丢线的搜索方向；中心小抖动忽略。 */
    if (!ctx->corner_direction_locked) {
        if (position < -LINE_TRACKING_SEARCH_DIRECTION_THRESHOLD) {
            ctx->search_direction = -1;
        } else if (position > LINE_TRACKING_SEARCH_DIRECTION_THRESHOLD) {
            ctx->search_direction = 1;
        }
    }

    /* 位置左负右正，差速turn采用相反误差，使车辆朝黑线方向转。 */
    out->steering_error = -control_position;
    int32_t abs_error = (out->steering_error < 0) ?
                        -out->steering_error : out->steering_error;
    if (LINE_TRACKING_PID_KP_SWITCH_THRESHOLD <= 0) {
        ctx->kp_high_active = true;
    } else if (ctx->kp_high_active) {
        if (abs_error < LINE_TRACKING_PID_KP_RELEASE_THRESHOLD) {
            ctx->kp_high_active = false;
        }
    } else if (abs_error >= LINE_TRACKING_PID_KP_SWITCH_THRESHOLD) {
        ctx->kp_high_active = true;
    }

    /* SWITCH=0时上面的状态恒为high；保留分段逻辑便于后续实验。 */
    int32_t selected_kp = ctx->kp_high_active ?
        LINE_TRACKING_PID_KP_HIGH_MILLI :
        LINE_TRACKING_PID_KP_LOW_MILLI;
    pid_pos_set_gain(&ctx->steering_pid,
                     selected_kp,
                     LINE_TRACKING_PID_KI_MILLI,
                     LINE_TRACKING_PID_KD_MILLI);
    int32_t requested_turn =
        pid_pos_compute_error(&ctx->steering_pid, out->steering_error);

    if (LINE_TRACKING_DEADBAND > 0 &&
        control_position < LINE_TRACKING_DEADBAND &&
        control_position > -LINE_TRACKING_DEADBAND) {
        requested_turn = 0;
    }
    /* 弯中短暂重捕可能把线投影到传感器另一侧。方向尚未稳定释放时，
     * 反向PD只允许原turn逐步回零，不能立刻反打。 */
    if (ctx->corner_direction_locked && requested_turn != 0 &&
        ((requested_turn < 0) != (ctx->corner_turn_sign < 0))) {
        requested_turn = 0;
    }
    out->requested_turn_rpm = requested_turn;

    if (ctx->steering_line_was_lost) {
        ctx->reacquire_blend_ticks =
            LINE_TRACKING_REACQUIRE_BLEND_TICKS;
        ctx->steering_line_was_lost = false;
    }
    if (ctx->reacquire_blend_ticks > 0U) {
        int32_t blended_turn = approach_turn(
            ctx->last_turn,
            requested_turn,
            LINE_TRACKING_REACQUIRE_BLEND_STEP_RPM);
        if (blended_turn != requested_turn) {
            requested_turn = blended_turn;
            out->reacquire_blending = true;
        }
        ctx->reacquire_blend_ticks--;
    }

    out->turn_rpm = apply_turn_slew(ctx, requested_turn);
    ctx->last_turn = out->turn_rpm;
}

/**
 * @brief 处理丢线帧并维持本次弯道的搜索方向。
 * @details 首次丢线锁存last_turn符号；若当时turn为0，则由最后明确的
 * 黑线位置推导方向，仍无方向时默认向右搜索。超过搜索周期后只设置
 * stop_required，由service决定故障类型并执行ESTOP。
 */
static void update_lost_line(line_tracking_control_t *ctx,
                             line_tracking_output_t *out)
{
    /* 首次丢线帧（有线→丢线上升沿）触发一声鸣叫 */
    if (!ctx->steering_line_was_lost) {
        buzzer_beep();
    }
    ctx->lost_ticks++;
    ctx->steering_line_was_lost = true;
    ctx->reacquire_blend_ticks = 0U;
    ctx->release_stable_ticks = 0U;
    out->position = ctx->last_position;
    out->steering_error = -ctx->last_position;

    if (!ctx->corner_direction_locked) {
        if (ctx->last_turn > 0) {
            ctx->corner_turn_sign = 1;
        } else if (ctx->last_turn < 0) {
            ctx->corner_turn_sign = -1;
        } else {
            /* 居中后突然丢线时last_turn可能为0：优先沿最后黑线侧搜索；
             * 从未形成明确侧向信息时约定默认向右，保证行为确定。 */
            if (ctx->search_direction == 0) {
                ctx->search_direction = 1;
            }
            ctx->corner_turn_sign =
                (ctx->search_direction < 0) ? 1 : -1;
        }
        ctx->corner_direction_locked = true;
    }

    out->turn_rpm = ctx->last_turn;
    out->requested_turn_rpm = out->turn_rpm;
    /* 丢线期间没有可信位置误差，清除PD历史，避免重捕时D项引用旧帧。 */
    pid_pos_reset(&ctx->steering_pid);

    /* 第一帧就没有检测到线时禁止盲目启动；运行中丢线则允许限时搜索。 */
    if (ctx->lost_ticks > LINE_TRACKING_LOST_SEARCH_TICKS ||
        !ctx->line_ever_detected) {
        out->stop_required = true;
        return;
    }

    int32_t min_search_turn = lost_search_min_turn(ctx);
    int32_t abs_turn = (out->turn_rpm < 0) ?
                       -out->turn_rpm : out->turn_rpm;
    bool direction_changed = out->turn_rpm != 0 &&
        ((out->turn_rpm < 0) != (ctx->corner_turn_sign < 0));
    if (abs_turn < min_search_turn || direction_changed) {
        out->turn_rpm = ctx->corner_turn_sign * min_search_turn;
        out->requested_turn_rpm = out->turn_rpm;
        ctx->last_turn = out->turn_rpm;
    }
}

/* ========================================================================== */
/* 纵向速度策略：弯速规划、base±turn合成和最终轮速整形                      */
/* ========================================================================== */

/** 按比例和绝对上限计算深弯基础速度，并保证至少为1RPM。 */
static int32_t corner_base_target(int32_t requested_base)
{
    int32_t corner_base =
        (requested_base * LINE_TRACKING_CORNER_SPEED_PERCENT) / 100;
    if (corner_base > LINE_TRACKING_CORNER_SPEED_MAX_RPM) {
        corner_base = LINE_TRACKING_CORNER_SPEED_MAX_RPM;
    }
    return (corner_base < 1) ? 1 : corner_base;
}

/**
 * @brief 根据横向位置规划本周期目标基础速度。
 * @return 直线区返回requested_base，深弯/丢线返回corner_base，中间区域
 * 按|position|线性插值；本函数只规划目标，不限制变化率。
 */
static int32_t tracking_base_target(int32_t requested_base,
                                    bool line_detected,
                                    int32_t position)
{
    int32_t corner_base = corner_base_target(requested_base);
    if (!line_detected) {
        return corner_base;
    }

    int32_t abs_position = (position < 0) ? -position : position;
    if (abs_position <= LINE_TRACKING_SPEED_FULL_POSITION) {
        return requested_base;
    }
    if (abs_position >= LINE_TRACKING_SPEED_CORNER_POSITION) {
        return corner_base;
    }

    int32_t span = LINE_TRACKING_SPEED_CORNER_POSITION -
                   LINE_TRACKING_SPEED_FULL_POSITION;
    int32_t reduction = (requested_base - corner_base) *
        (abs_position - LINE_TRACKING_SPEED_FULL_POSITION) / span;
    return requested_base - reduction;
}

/**
 * @brief 以不对称斜坡让当前基础速度靠近目标。
 * @details 出弯加速使用固定小步长；进弯减速按START速度同比放大，确保
 * 例如150RPM不会仍按50RPM的减速能力处理。减速快、加速慢可降低冲线风险。
 */
static int32_t approach_base(int32_t current,
                             int32_t target,
                             int32_t requested_base)
{
    if (current < target) {
        int32_t next = current +
                       LINE_TRACKING_BASE_ACCEL_RPM_PER_TICK;
        return (next > target) ? target : next;
    }
    if (current > target) {
        int32_t decel_step =
            (requested_base *
             LINE_TRACKING_BASE_DECEL_RPM_AT_REFERENCE +
             LINE_TRACKING_BASE_DECEL_REFERENCE_RPM - 1) /
            LINE_TRACKING_BASE_DECEL_REFERENCE_RPM;
        if (decel_step < LINE_TRACKING_BASE_DECEL_RPM_AT_REFERENCE) {
            decel_step = LINE_TRACKING_BASE_DECEL_RPM_AT_REFERENCE;
        }
        int32_t next = current - decel_step;
        return (next < target) ? target : next;
    }
    return current;
}

/**
 * @brief 限制单轮目标绝对值增大的速度，不限制减速和制动。
 * @details 目标需要换向时先立即回到0，下周期再从0向反方向加速；这样
 * 避免直接跨零反打，同时不拖慢转弯内轮减速。
 */
static int32_t limit_wheel_accel(int32_t current, int32_t target)
{
    if (current != 0 && target != 0 &&
        ((current < 0) != (target < 0))) {
        return 0;
    }

    int32_t current_abs = (current < 0) ? -current : current;
    int32_t target_abs = (target < 0) ? -target : target;
    if (target_abs <= current_abs) {
        return target;
    }

    int32_t next_abs = current_abs +
                       LINE_TRACKING_WHEEL_ACCEL_RPM_PER_TICK;
    if (next_abs > target_abs) {
        next_abs = target_abs;
    }
    return (target < 0) ? -next_abs : next_abs;
}

/**
 * @brief 将横向turn转换成最终双轮目标。
 * @details 顺序不能交换：先维护弯速保持状态，再平滑base，然后计算
 * left=base-turn/right=base+turn，最后分别执行只限加速整形。
 */
static void update_motion(line_tracking_control_t *ctx,
                          line_tracking_output_t *out)
{
    int32_t abs_position = (out->position < 0) ?
                           -out->position : out->position;

    /* 丢线期间保持计时器满值而不递减；重新捕线或仍处于深弯时重新
     * 装载保持时间，防止传感器刚碰到线便立刻恢复测试直线速度。 */
    if (!out->line_detected) {
        ctx->motion_line_was_lost = true;
        ctx->corner_recovery_ticks =
            LINE_TRACKING_CORNER_RECOVERY_TICKS;
    } else if (ctx->motion_line_was_lost ||
               abs_position >= LINE_TRACKING_SPEED_CORNER_POSITION) {
        ctx->motion_line_was_lost = false;
        ctx->corner_recovery_ticks =
            LINE_TRACKING_CORNER_RECOVERY_TICKS;
    }

    int32_t target_base = tracking_base_target(
        ctx->requested_base_rpm,
        out->line_detected,
        out->position);
    /* 只有持续看见有效线才消耗保持时间；再次丢线会在上面重新装满。 */
    if (ctx->corner_recovery_ticks > 0U) {
        target_base = corner_base_target(ctx->requested_base_rpm);
        if (out->line_detected) {
            ctx->corner_recovery_ticks--;
        }
    }
    ctx->current_base_rpm = approach_base(
        ctx->current_base_rpm,
        target_base,
        ctx->requested_base_rpm);
    out->base_rpm = ctx->current_base_rpm;

    int32_t raw_left = util_clamp_i64_to_i32(
        (int64_t)out->base_rpm - out->turn_rpm);
    int32_t raw_right = util_clamp_i64_to_i32(
        (int64_t)out->base_rpm + out->turn_rpm);
    ctx->last_left_target_rpm = limit_wheel_accel(
        ctx->last_left_target_rpm, raw_left);
    ctx->last_right_target_rpm = limit_wheel_accel(
        ctx->last_right_target_rpm, raw_right);
    out->left_target_rpm = ctx->last_left_target_rpm;
    out->right_target_rpm = ctx->last_right_target_rpm;
}

/* ========================================================================== */
/* 对外入口：运行态update推进状态，preview严格保持无状态                    */
/* ========================================================================== */

void line_tracking_control_update(line_tracking_control_t *ctx,
                                  const gray_sensor_data_t *sensor,
                                  line_tracking_output_t *out)
{
    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));

    if (ctx == NULL || !analyze_sensor(sensor, out)) {
        out->stop_required = true;
        return;
    }

    /* 转向阶段可能产生stop_required；只有安全时才继续生成轮速目标。 */
    if (out->line_detected) {
        update_detected_line(ctx, out);
    } else {
        update_lost_line(ctx, out);
    }
    if (!out->stop_required) {
        update_motion(ctx, out);
    }
    buzzer_tick();
}

void line_tracking_control_preview(const gray_sensor_data_t *sensor,
                                   line_tracking_output_t *out)
{
    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));
    (void)analyze_sensor(sensor, out);
}
