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
#define LINE_PID_KP_MILLI             6
#define LINE_PID_KI_MILLI             0
#define LINE_PID_KD_MILLI             12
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
    ctx->base_rpm = 0;
    pid_pos_init(&ctx->steering_pid,
                 LINE_PID_KP_MILLI,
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
     * base 提高时限幅自动放大，不写死。 */
    int32_t limit = (base_rpm * 3) / 2;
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
    pid_pos_set_gain(&ctx->steering_pid, kp_milli, ki_milli, kd_milli);
}

void line_tracking_control_set_turn_limit(line_tracking_control_t *ctx,
                                          int32_t limit_rpm)
{
    if (ctx == NULL || limit_rpm <= 0) {
        return;
    }
    pid_pos_set_output_limit(&ctx->steering_pid, -limit_rpm, limit_rpm);
}

void line_tracking_control_set_deadband(line_tracking_control_t *ctx,
                                        int32_t deadband)
{
    if (ctx == NULL) {
        return;
    }
    ctx->deadband = (deadband < 0) ? 0 : deadband;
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
        if (position < -128) {
            ctx->search_direction = -1;
        } else if (position > 128) {
            ctx->search_direction = 1;
        }
        /* 正常循线只发布turn，不在纯算法层混入基础速度或轮速合成。 */
        out->line_detected = true;
        out->position = position;
        out->steering_error = -position;
        out->turn_rpm = pid_pos_compute_error(&ctx->steering_pid,
                                              out->steering_error);
        /* 死区：直线小偏差时不修正，抑制回正欠阻尼振荡引起的左右摆动。 */
        if (ctx->deadband > 0 && position < ctx->deadband &&
            position > -ctx->deadband) {
            out->turn_rpm = 0;
            pid_pos_reset(&ctx->steering_pid);
        }
        return;
    }

    ctx->lost_ticks++;
    out->position = ctx->last_position;
    out->steering_error = -ctx->last_position;
    /* 丢线时沿最后检测到的位置方向继续转向，而非固定±12。
     * 直角弯进弯瞬间丢线，黑线实际在前方延续方向，沿用进弯转向
     * 能让车继续转过弯头；固定方向搜索可能反向冲出。
     * 用 PID 按 last_position 算 turn，力度随偏离增大，比固定值强。 */
    out->turn_rpm = pid_pos_compute_error(&ctx->steering_pid,
                                          out->steering_error);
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
