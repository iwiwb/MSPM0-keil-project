#include "control/line_tracking_control.h"
#include "common/util.h"
#include <stddef.h>
#include <string.h>

/* 初始参数仅用于低速落地验证，后续在安全调试分支中实测整定。 */
#define LINE_PID_KP_MILLI             3
#define LINE_PID_KI_MILLI             0
#define LINE_PID_KD_MILLI             8
#define LINE_TURN_LIMIT_RPM           25
#define LINE_BASE_MAX_RPM             20
#define LINE_BASE_MIN_RPM             10
#define LINE_STRENGTH_MIN             800U
#define LINE_LOST_SEARCH_TICKS        30U
#define LINE_LOST_SEARCH_TURN_RPM     12
#define LINE_POSITION_FULL_SCALE      (7 * 1024)

static const int8_t g_line_weights[GRAY_SENSOR_CHANNEL_COUNT] = {
    -7, -5, -3, -1, 1, 3, 5, 7
};

void line_tracking_control_init(line_tracking_control_t *ctx)
{
    if (ctx == NULL) {
        return;
    }
    memset(ctx, 0, sizeof(*ctx));
    pid_pos_init(&ctx->steering_pid,
                 LINE_PID_KP_MILLI,
                 LINE_PID_KI_MILLI,
                 LINE_PID_KD_MILLI,
                 -LINE_TURN_LIMIT_RPM,
                 LINE_TURN_LIMIT_RPM);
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

    for (channel = 0U; channel < GRAY_SENSOR_CHANNEL_COUNT; channel++) {
        uint32_t strength = GRAY_SENSOR_ADC_FULL_SCALE -
                            sensor->normalized[channel];
        strength_sum += strength;
        weighted_sum += (int64_t)strength * g_line_weights[channel] * 1024;
    }
    out->line_strength = strength_sum;

    if (strength_sum >= LINE_STRENGTH_MIN) {
        int32_t position = (int32_t)(weighted_sum / strength_sum);
        int32_t abs_position = util_abs_i32(position);
        int32_t speed_reduction =
            ((LINE_BASE_MAX_RPM - LINE_BASE_MIN_RPM) * abs_position) /
            LINE_POSITION_FULL_SCALE;

        if (speed_reduction > (LINE_BASE_MAX_RPM - LINE_BASE_MIN_RPM)) {
            speed_reduction = LINE_BASE_MAX_RPM - LINE_BASE_MIN_RPM;
        }

        ctx->lost_ticks = 0U;
        ctx->last_position = position;
        ctx->line_ever_detected = true;
        if (position < -128) {
            ctx->search_direction = -1;
        } else if (position > 128) {
            ctx->search_direction = 1;
        }
        out->line_detected = true;
        out->position = position;
        out->steering_error = -position;
        out->base_rpm = LINE_BASE_MAX_RPM - speed_reduction;
        out->turn_rpm = pid_pos_compute_error(&ctx->steering_pid,
                                              out->steering_error);
        out->left_target_rpm = out->base_rpm - out->turn_rpm;
        out->right_target_rpm = out->base_rpm + out->turn_rpm;
        return;
    }

    ctx->lost_ticks++;
    out->position = ctx->last_position;
    out->steering_error = -ctx->last_position;
    pid_pos_reset(&ctx->steering_pid);

    if (ctx->lost_ticks > LINE_LOST_SEARCH_TICKS ||
        !ctx->line_ever_detected) {
        out->stop_required = true;
        return;
    }

    /* 丢线短时按最后明确方向原地搜索；居中丢线时使用默认右侧搜索。 */
    if (ctx->search_direction == 0) {
        ctx->search_direction = 1;
    }
    out->turn_rpm = (ctx->search_direction < 0) ?
                    LINE_LOST_SEARCH_TURN_RPM : -LINE_LOST_SEARCH_TURN_RPM;
    out->left_target_rpm = -out->turn_rpm;
    out->right_target_rpm = out->turn_rpm;
}
