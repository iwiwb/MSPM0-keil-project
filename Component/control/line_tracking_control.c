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
#include "common/util.h"
#include <stddef.h>
#include <string.h>

static const int8_t g_line_weights[GRAY_SENSOR_CHANNEL_COUNT] =
    LINE_TRACKING_POSITION_WEIGHTS;

/** 无状态提取强度、判线结果和位置；运行态与停止态预览共用。 */
static bool analyze_sensor(const gray_sensor_data_t *sensor,
                           line_tracking_output_t *out)
{
    int64_t weighted_sum = 0;
    uint32_t strength_sum = 0U;

    if (sensor == NULL || !sensor->adc_ok ||
        sensor->valid_mask != 0xFFU) {
        return false;
    }
    out->sensor_valid = true;

    for (uint8_t channel = 0U;
         channel < GRAY_SENSOR_CHANNEL_COUNT;
         channel++) {
        uint32_t strength = GRAY_SENSOR_ADC_FULL_SCALE -
                            sensor->normalized[channel];
        strength_sum += strength;
        if (strength > out->line_peak_strength) {
            out->line_peak_strength = (uint16_t)strength;
        }
        if (strength >= GRAY_SENSOR_LINE_STRONG_MIN) {
            out->strong_channel_count++;
        }
        weighted_sum += (int64_t)strength * g_line_weights[channel] *
                        LINE_TRACKING_POSITION_SCALE;
    }
    out->line_strength = strength_sum;

    /* 0路强黑为全白，5~8路强黑为过宽黑区/阴影，均按丢线处理。 */
    out->line_detected = out->strong_channel_count > 0U &&
        out->strong_channel_count <= GRAY_SENSOR_LINE_STRONG_CHANNEL_MAX;
    if (out->line_detected) {
        out->position = (int32_t)(weighted_sum / strength_sum);
    }
    return true;
}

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

static int32_t lost_search_min_turn(const line_tracking_control_t *ctx)
{
    int32_t min_turn =
        (ctx->requested_base_rpm *
         LINE_TRACKING_LOST_SEARCH_TURN_PERCENT + 99) / 100;
    return (min_turn < 1) ? 1 : min_turn;
}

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

/** 更新有效线上的PD、方向锁存和重捕平滑。 */
static void update_detected_line(line_tracking_control_t *ctx,
                                 line_tracking_output_t *out)
{
    int32_t position = out->position;
    int32_t abs_position = (position < 0) ? -position : position;

    ctx->lost_ticks = 0U;
    ctx->last_position = position;
    ctx->line_ever_detected = true;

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

    if (!ctx->corner_direction_locked) {
        if (position < -LINE_TRACKING_SEARCH_DIRECTION_THRESHOLD) {
            ctx->search_direction = -1;
        } else if (position > LINE_TRACKING_SEARCH_DIRECTION_THRESHOLD) {
            ctx->search_direction = 1;
        }
    }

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

/** 更新丢线搜索；service只负责执行stop_required，不参与方向策略。 */
static void update_lost_line(line_tracking_control_t *ctx,
                             line_tracking_output_t *out)
{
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
    pid_pos_reset(&ctx->steering_pid);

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

static int32_t corner_base_target(int32_t requested_base)
{
    int32_t corner_base =
        (requested_base * LINE_TRACKING_CORNER_SPEED_PERCENT) / 100;
    if (corner_base > LINE_TRACKING_CORNER_SPEED_MAX_RPM) {
        corner_base = LINE_TRACKING_CORNER_SPEED_MAX_RPM;
    }
    return (corner_base < 1) ? 1 : corner_base;
}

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

/** 弯道调速、base±turn合成和最终轮速整形。 */
static void update_motion(line_tracking_control_t *ctx,
                          line_tracking_output_t *out)
{
    int32_t abs_position = (out->position < 0) ?
                           -out->position : out->position;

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

    if (out->line_detected) {
        update_detected_line(ctx, out);
    } else {
        update_lost_line(ctx, out);
    }
    if (!out->stop_required) {
        update_motion(ctx, out);
    }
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
