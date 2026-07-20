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

/* 2026-07 A/B确认：原分支单一PD回正基本不摆动。
 * 分段Kp、死区、位置低通和turn slew保留为在线实验能力，默认全部关闭。 */
#define LINE_PID_KP_HIGH_MILLI        6
#define LINE_PID_KP_LOW_MILLI         6
#define LINE_PID_KP_SWITCH_THRESHOLD  0
#define LINE_PID_KP_RELEASE_THRESHOLD 0
#define LINE_PID_KI_MILLI             0
#define LINE_PID_KD_MILLI             12
#define LINE_DEADBAND_DEFAULT         0
#define LINE_POSITION_FILTER_CUTOFF   0
#define LINE_TURN_SLEW_UP_DEFAULT     0
#define LINE_TURN_SLEW_DOWN_DEFAULT   0
#define LINE_TURN_LIMIT_DEFAULT_RPM   25   /* init 默认，set_base_rpm 后动态更新 */
#define LINE_LOST_SEARCH_TICKS        500U
/* 丢线turn始终按启动基础速度同比缩放：50RPM->12，100RPM->24。 */
#define LINE_LOST_SEARCH_TURN_PERCENT     24
#define LINE_DIRECTION_RELEASE_POSITION   800
#define LINE_DIRECTION_RELEASE_TICKS      5U
/* 重捕后200ms内限制所有差速变化，避免边缘碰线时单轮目标突跳。 */
#define LINE_REACQUIRE_BLEND_STEP_RPM 3
#define LINE_REACQUIRE_BLEND_TICKS    20U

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
    ctx->line_was_lost = false;
    ctx->reacquire_blend_ticks = 0U;
    ctx->corner_direction_locked = false;
    ctx->corner_turn_sign = 0;
    ctx->release_stable_ticks = 0U;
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

static int32_t lost_search_min_turn(const line_tracking_control_t *ctx)
{
    int32_t min_turn =
        (ctx->base_rpm * LINE_LOST_SEARCH_TURN_PERCENT + 99) / 100;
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
    uint16_t peak_strength = 0U;
    uint8_t strong_channel_count = 0U;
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
        if (strength > peak_strength) {
            peak_strength = (uint16_t)strength;
        }
        if (strength >= GRAY_SENSOR_LINE_STRONG_MIN) {
            strong_channel_count++;
        }
        weighted_sum += (int64_t)strength * g_line_weights[channel] * 1024;
    }
    out->line_strength = strength_sum;
    out->line_peak_strength = peak_strength;
    out->strong_channel_count = strong_channel_count;

    /* 使用无历史滞回的逐路强度判线：全白(0路强黑)和整片黑色/阴影
     * (5~8路强黑)都不能当作“居中黑线”；正常线宽实测为2路强黑。 */
    if (strong_channel_count > 0U &&
        strong_channel_count <= GRAY_SENSOR_LINE_STRONG_CHANNEL_MAX) {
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
        /* 丢线后需连续确认50ms才结束方向锁存。车身仍有偏航时，重新
         * 压线往往先表现为黑线稳定出现在转弯方向对侧，不一定先居中；
         * 因此“已居中”或“稳定越过中心”都可解锁，单帧跳边不会。 */
        if (ctx->corner_direction_locked) {
            bool crossed_center = position != 0 &&
                ((position < 0) == (ctx->corner_turn_sign < 0));
            if (abs_position <= LINE_DIRECTION_RELEASE_POSITION ||
                crossed_center) {
                if (ctx->release_stable_ticks < LINE_DIRECTION_RELEASE_TICKS) {
                    ctx->release_stable_ticks++;
                }
            } else {
                ctx->release_stable_ticks = 0U;
            }
            if (ctx->release_stable_ticks >= LINE_DIRECTION_RELEASE_TICKS) {
                ctx->corner_direction_locked = false;
                ctx->corner_turn_sign = 0;
                ctx->release_stable_ticks = 0U;
            }
        }
        if (!ctx->corner_direction_locked) {
            if (position < -128) {
                ctx->search_direction = -1;
            } else if (position > 128) {
                ctx->search_direction = 1;
            }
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
        /* 锁存期间若边缘重捕给出反向turn，只允许原方向逐步回零，禁止
         * 在尚未确认回到中心前反向打轮。 */
        if (ctx->corner_direction_locked && requested_turn != 0 &&
            ((requested_turn < 0) != (ctx->corner_turn_sign < 0))) {
            requested_turn = 0;
        }
        out->requested_turn_rpm = requested_turn;
        /* 边缘重捕第一帧既可能同向猛增，也可能随后反向。重捕后200ms内
         * 对所有turn变化限速；正常循线仍保持原始PD的即时响应。 */
        if (ctx->line_was_lost) {
            ctx->reacquire_blend_ticks = LINE_REACQUIRE_BLEND_TICKS;
            ctx->line_was_lost = false;
        }
        if (ctx->reacquire_blend_ticks > 0U) {
            int32_t blended_turn = approach_turn(
                ctx->last_turn, requested_turn,
                LINE_REACQUIRE_BLEND_STEP_RPM);
            if (blended_turn != requested_turn) {
                requested_turn = blended_turn;
                out->reacquire_blending = true;
            }
            ctx->reacquire_blend_ticks--;
        }
        out->turn_rpm = apply_turn_slew(ctx, requested_turn);
        ctx->last_turn = out->turn_rpm;   /* 保存供丢线时复用 */
        return;
    }

    ctx->lost_ticks++;
    ctx->line_was_lost = true;
    ctx->reacquire_blend_ticks = 0U;
    /* 出弯释放必须建立在线连续可见的基础上；任一丢线帧都中断确认，
     * 禁止把弯中多次闪现的反侧黑线跨段累计成一次成功回正。 */
    ctx->release_stable_ticks = 0U;
    out->position = ctx->last_position;
    out->steering_error = -ctx->last_position;
    /* 首次丢线时锁存实际turn方向。后续即使边缘重捕的位置跳到另一侧，
     * 也不能改变本次过弯的搜索方向。 */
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
        ctx->release_stable_ticks = 0U;
    }

    /* 丢线时复用上一周期turn并沿锁存方向继续搜索。 */
    out->turn_rpm = ctx->last_turn;
    out->requested_turn_rpm = out->turn_rpm;
    pid_pos_reset(&ctx->steering_pid);

    if (ctx->lost_ticks > LINE_LOST_SEARCH_TICKS ||
        !ctx->line_ever_detected) {
        out->stop_required = true;
        return;
    }

    /* 丢线前turn可能很小；按启动速度比例补足搜索差速，并始终使用
     * 首次丢线时锁存的方向。 */
    int32_t min_search_turn = lost_search_min_turn(ctx);
    int32_t abs_turn = (out->turn_rpm < 0) ?
                       -out->turn_rpm : out->turn_rpm;
    bool turn_direction_changed = out->turn_rpm != 0 &&
        ((out->turn_rpm < 0) != (ctx->corner_turn_sign < 0));
    if (abs_turn < min_search_turn || turn_direction_changed) {
        out->turn_rpm = ctx->corner_turn_sign * min_search_turn;
        out->requested_turn_rpm = out->turn_rpm;
        ctx->last_turn = out->turn_rpm;
    }
}
