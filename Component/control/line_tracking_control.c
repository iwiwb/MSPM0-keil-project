/**
 * @file line_tracking_control.c
 * @brief 八路灰度循线纯算法外环。
 *
 * @details 本文件不依赖FreeRTOS、编码器或电机驱动，只把灰度位置误差
 * 转换为差速修正turn_rpm。基础速度和左右轮目标由上层设置与合成，结构
 * 对应“角度外环输出turn，速度内环接收base±turn”的串级控制边界。
 */
#include "control/line_tracking_control.h"
#include <stddef.h>
#include <string.h>

/* 初始参数仅用于低速落地验证，后续在安全调试分支中实测整定。 */
#define LINE_PID_KP_HIGH_MILLI        10
#define LINE_PID_KP_LOW_MILLI         7
#define LINE_PID_KP_SWITCH_THRESHOLD  3500
#define LINE_PID_KP_RELEASE_THRESHOLD 2500
#define LINE_PID_KI_MILLI             0
#define LINE_PID_KD_MILLI             10
#define LINE_DEADBAND_DEFAULT         600
#define LINE_POSITION_FILTER_CUTOFF   1500
#define LINE_TURN_SLEW_UP_DEFAULT     8
#define LINE_TURN_SLEW_DOWN_DEFAULT   8
#define LINE_TURN_LIMIT_DEFAULT_RPM   25   /* init 默认，set_base_rpm 后动态更新 */
#define LINE_STRENGTH_MIN             800U
#define LINE_LOST_SEARCH_TICKS        500U
#define LINE_LOST_SEARCH_TURN_RPM     12

static const int8_t g_line_weights[GRAY_SENSOR_CHANNEL_COUNT] = {
    -7, -5, -3, -1, 1, 3, 5, 7
};

void line_tracking_control_init(line_tracking_control_t *ctx)
{
    if (ctx == NULL) {
        return;
    }
    memset(ctx, 0, sizeof(*ctx));
    ctx->kp_high_milli = LINE_PID_KP_HIGH_MILLI;
    ctx->kp_low_milli = LINE_PID_KP_LOW_MILLI;
    ctx->kp_switch_threshold = LINE_PID_KP_SWITCH_THRESHOLD;
    ctx->kp_release_threshold = LINE_PID_KP_RELEASE_THRESHOLD;
    ctx->kp_high_active = false;
    ctx->deadband = LINE_DEADBAND_DEFAULT;
    ctx->position_filter_cutoff = LINE_POSITION_FILTER_CUTOFF;
    ctx->filtered_position = 0;
    ctx->turn_slew_up_rpm = LINE_TURN_SLEW_UP_DEFAULT;
    ctx->turn_slew_down_rpm = LINE_TURN_SLEW_DOWN_DEFAULT;
    ctx->base_rpm = 0;
    pid_pos_init(&ctx->steering_pid,
                 ctx->kp_high_milli,
                 LINE_PID_KI_MILLI,
                 LINE_PID_KD_MILLI,
                 -LINE_TURN_LIMIT_DEFAULT_RPM,
                 LINE_TURN_LIMIT_DEFAULT_RPM);
}

void line_tracking_control_reset(line_tracking_control_t *ctx)
{
    if (ctx == NULL) {
        return;
    }
    ctx->last_position = 0;
    ctx->filtered_position = 0;
    ctx->last_turn = 0;
    ctx->kp_high_active = false;
    ctx->search_direction = 0;
    ctx->lost_ticks = 0U;
    ctx->line_ever_detected = false;
    pid_pos_reset(&ctx->steering_pid);
}

void line_tracking_control_set_base_rpm(line_tracking_control_t *ctx,
                                        int32_t base_rpm)
{
    if (ctx == NULL || base_rpm <= 0) {
        return;
    }
    ctx->base_rpm = base_rpm;
    /* turn_limit = base × 1.5，内轮可反转 base/2 实现急转。
     * 若调试命令设置了固定 override，START 不覆盖它。 */
    int32_t limit = (base_rpm * 3) / 2;
    if (ctx->turn_limit_override_rpm > 0) {
        limit = ctx->turn_limit_override_rpm;
    }
    pid_pos_set_output_limit(&ctx->steering_pid, -limit, limit);
}

void line_tracking_control_set_gain(line_tracking_control_t *ctx,
                                    int32_t kp_milli,
                                    int32_t ki_milli,
                                    int32_t kd_milli)
{
    if (ctx == NULL) {
        return;
    }
    ctx->kp_high_milli = kp_milli;
    pid_pos_set_gain(&ctx->steering_pid, kp_milli, ki_milli, kd_milli);
}

void line_tracking_control_set_low_gain(line_tracking_control_t *ctx,
                                        int32_t kp_low_milli,
                                        int32_t threshold)
{
    if (ctx == NULL || kp_low_milli < 0) {
        return;
    }
    ctx->kp_low_milli = kp_low_milli;
    ctx->kp_switch_threshold = (threshold < 0) ? 0 : threshold;
    ctx->kp_release_threshold = (ctx->kp_switch_threshold > 500) ?
                                ctx->kp_switch_threshold - 500 : 0;
    ctx->kp_high_active = false;
}

void line_tracking_control_set_turn_limit(line_tracking_control_t *ctx,
                                          int32_t limit_rpm)
{
    if (ctx == NULL) {
        return;
    }
    ctx->turn_limit_override_rpm = (limit_rpm < 0) ? 0 : limit_rpm;
    int32_t limit = ctx->turn_limit_override_rpm;
    if (limit == 0) {
        limit = (ctx->base_rpm > 0) ? (ctx->base_rpm * 3) / 2 :
                LINE_TURN_LIMIT_DEFAULT_RPM;
    }
    pid_pos_set_output_limit(&ctx->steering_pid, -limit, limit);
}

void line_tracking_control_set_deadband(line_tracking_control_t *ctx,
                                        int32_t deadband)
{
    if (ctx == NULL) {
        return;
    }
    ctx->deadband = (deadband < 0) ? 0 : deadband;
}

void line_tracking_control_set_position_filter(line_tracking_control_t *ctx,
                                               int32_t cutoff)
{
    if (ctx == NULL) {
        return;
    }
    ctx->position_filter_cutoff = (cutoff < 0) ? 0 : cutoff;
    ctx->filtered_position = 0;
}

void line_tracking_control_set_turn_slew(line_tracking_control_t *ctx,
                                         int32_t rise_rpm,
                                         int32_t fall_rpm)
{
    if (ctx == NULL) {
        return;
    }
    ctx->turn_slew_up_rpm = (rise_rpm < 0) ? 0 : rise_rpm;
    ctx->turn_slew_down_rpm = (fall_rpm < 0) ? 0 : fall_rpm;
}

static int32_t apply_turn_slew(line_tracking_control_t *ctx,
                               int32_t requested)
{
    int32_t current = ctx->last_turn;
    int32_t current_abs = (current < 0) ? -current : current;
    int32_t requested_abs = (requested < 0) ? -requested : requested;
    bool same_direction = (current == 0 || requested == 0 ||
                           ((current < 0) == (requested < 0)));
    bool magnitude_increasing = same_direction &&
                                 requested_abs > current_abs;
    int32_t slew = magnitude_increasing ? ctx->turn_slew_up_rpm :
                                          ctx->turn_slew_down_rpm;
    if (slew <= 0) {
        return requested;
    }
    int32_t delta = requested - current;
    if (delta > slew) {
        return current + slew;
    }
    if (delta < -slew) {
        return current - slew;
    }
    return requested;
}

void line_tracking_control_update(line_tracking_control_t *ctx,
                                  const gray_sensor_data_t *sensor,
                                  line_tracking_output_t *out)
{
    int64_t weighted_sum = 0;
    uint32_t strength_sum = 0U;
    uint8_t channel;

    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));

    if (ctx == NULL || sensor == NULL || !sensor->adc_ok ||
        sensor->valid_mask != 0xFFU) {
        out->stop_required = true;
        return;
    }
    out->sensor_valid = true;

    /* 黑色越深strength越大，使用八路空间权重计算黑线中心位置。 */
    for (channel = 0U; channel < GRAY_SENSOR_CHANNEL_COUNT; channel++) {
        uint32_t strength = GRAY_SENSOR_ADC_FULL_SCALE -
                            sensor->normalized[channel];
        strength_sum += strength;
        weighted_sum += (int64_t)strength * g_line_weights[channel] * 1024;
    }
    out->line_strength = strength_sum;

    if (strength_sum >= LINE_STRENGTH_MIN) {
        int32_t position = (int32_t)(weighted_sum / strength_sum);

        ctx->lost_ticks = 0U;
        ctx->last_position = position;
        ctx->line_ever_detected = true;

        int32_t abs_position = (position < 0) ? -position : position;
        if (ctx->position_filter_cutoff > 0 &&
            abs_position < ctx->position_filter_cutoff) {
            ctx->filtered_position =
                (ctx->filtered_position * 3 + position) / 4;
        } else {
            ctx->filtered_position = position;
        }
        int32_t control_position = ctx->filtered_position;
        if (position < -128) {
            ctx->search_direction = -1;
        } else if (position > 128) {
            ctx->search_direction = 1;
        }
        /* 正常循线只发布turn，不在纯算法层混入基础速度或轮速合成。 */
        out->line_detected = true;
        out->position = position;  /* telemetry 保留原始位置 */
        out->steering_error = -control_position;

        /* 分段 Kp：小偏差柔和回正，大偏差快速过弯；共用同一 PID
         * 状态，避免切换两个控制器时输出/历史误差跳变。 */
        int32_t abs_error = (out->steering_error < 0) ?
                            -out->steering_error : out->steering_error;
        if (ctx->kp_switch_threshold <= 0) {
            ctx->kp_high_active = true;
        } else if (ctx->kp_high_active) {
            if (abs_error < ctx->kp_release_threshold) {
                ctx->kp_high_active = false;
            }
        } else if (abs_error >= ctx->kp_switch_threshold) {
            ctx->kp_high_active = true;
        }
        int32_t selected_kp = ctx->kp_high_active ?
                              ctx->kp_high_milli : ctx->kp_low_milli;
        pid_pos_set_gain(&ctx->steering_pid,
                         selected_kp,
                         ctx->steering_pid.ki_milli,
                         ctx->steering_pid.kd_milli);
        int32_t requested_turn = pid_pos_compute_error(&ctx->steering_pid,
                                                       out->steering_error);
        /* 死区：直线小偏差时目标 turn=0，但仍通过 slew 平滑回零，
         * 不 reset PID，保持状态连续，避免进出死区时 turn 跳变。 */
        if (ctx->deadband > 0 && control_position < ctx->deadband &&
            control_position > -ctx->deadband) {
            requested_turn = 0;
        }
        out->turn_rpm = apply_turn_slew(ctx, requested_turn);
        ctx->last_turn = out->turn_rpm;   /* 保存供丢线时复用 */
        return;
    }

    ctx->lost_ticks++;
    out->position = ctx->last_position;
    out->steering_error = -ctx->last_position;
    /* 丢线时复用上一周期 turn，延续进弯动作。
     * 直角弯丢线时 last_position 的左右语义失效(黑线在前方)，
     * 按 position 算 turn 可能反向；复用上周期 turn 方向一定正确。 */
    out->turn_rpm = ctx->last_turn;
    pid_pos_reset(&ctx->steering_pid);

    if (ctx->lost_ticks > LINE_LOST_SEARCH_TICKS ||
        !ctx->line_ever_detected) {
        out->stop_required = true;
        return;
    }

    /* last_position 为 0 时没有明确方向，默认右侧搜索。 */
    if (ctx->search_direction == 0) {
        ctx->search_direction = 1;
    }
    /* turn 已按 last_position 用 PID 计算，这里仅保证方向不为 0。 */
    if (out->turn_rpm == 0) {
        out->turn_rpm = (ctx->search_direction < 0) ?
                        LINE_LOST_SEARCH_TURN_RPM : -LINE_LOST_SEARCH_TURN_RPM;
    }
}
