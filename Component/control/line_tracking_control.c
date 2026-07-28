/**
 * @file line_tracking_control.c
 * @brief 八路灰度加权位置 + PD 差速控制。
 */
#include "control/line_tracking_control.h"
#include "control/line_tracking_config.h"
#include "common/util.h"
#include <stddef.h>
#include <string.h>

/* 下标必须与gray_sensor的左到右通道顺序一致。 */
static const int8_t g_line_weights[GRAY_SENSOR_CHANNEL_COUNT] =
    LINE_TRACKING_POSITION_WEIGHTS;

/** 无明显黑线或传感器帧无效时返回false，调用方保持直行。 */
static bool calculate_position(const gray_sensor_data_t *sensor,
                               line_tracking_output_t *out)
{
    int64_t weighted_sum = 0;
    uint32_t strength_sum = 0U;

    out->position = 0;
    if (sensor == NULL || !sensor->adc_ok || sensor->valid_mask != 0xFFU) {
        return false;
    }

    /* normalized越小表示越黑，转换后strength越大表示黑线越明显。 */
    for (uint8_t channel = 0U;
         channel < GRAY_SENSOR_CHANNEL_COUNT;
         channel++) {
        uint16_t strength = (uint16_t)(GRAY_SENSOR_ADC_FULL_SCALE -
                                       sensor->normalized[channel]);
        strength_sum += strength;
        if (strength > out->line_peak_strength) {
            out->line_peak_strength = strength;
        }
        if (strength >= GRAY_SENSOR_LINE_STRONG_MIN) {
            out->strong_channel_count++;
        }
        weighted_sum += (int64_t)strength * g_line_weights[channel] *
                        LINE_TRACKING_POSITION_SCALE;
    }

    /* 没有任一路达到强黑阈值时不使用噪声计算位置。 */
    if (strength_sum == 0U ||
        out->line_peak_strength < GRAY_SENSOR_LINE_STRONG_MIN) {
        return false;
    }
    /* 加权平均结果左负右正，0表示黑线位于传感器中心。 */
    out->position = (int32_t)(weighted_sum / strength_sum);
    return true;
}

void line_tracking_control_init(line_tracking_control_t *ctx)
{
    if (ctx == NULL) {
        return;
    }

    memset(ctx, 0, sizeof(*ctx));
    /* 循迹只使用P和D，积分系数固定为0。START时再设置实际限幅。 */
    pid_pos_init(&ctx->steering_pid,
                 LINE_TRACKING_PID_KP_MILLI,
                 0,
                 LINE_TRACKING_PID_KD_MILLI,
                 -1,
                 1);
}

void line_tracking_control_reset(line_tracking_control_t *ctx)
{
    if (ctx == NULL) {
        return;
    }
    ctx->base_rpm = 0;
    pid_pos_reset(&ctx->steering_pid);
}

void line_tracking_control_start(line_tracking_control_t *ctx,
                                 int32_t base_rpm)
{
    if (ctx == NULL || base_rpm <= 0) {
        return;
    }

    line_tracking_control_reset(ctx);
    ctx->base_rpm = base_rpm;

    /* turn上限随基础速度同比变化，例如100RPM、150%得到±150RPM。 */
    int32_t turn_limit = util_clamp_i64_to_i32(
        ((int64_t)base_rpm * LINE_TRACKING_TURN_LIMIT_PERCENT) / 100);
    if (turn_limit < 1) {
        turn_limit = 1;
    }
    pid_pos_set_output_limit(&ctx->steering_pid,
                             -turn_limit,
                             turn_limit);
}

void line_tracking_control_update(line_tracking_control_t *ctx,
                                  const gray_sensor_data_t *sensor,
                                  line_tracking_output_t *out)
{
    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));
    if (ctx == NULL) {
        return;
    }

    bool line_visible = calculate_position(sensor, out);

    /* 位置左负右正，取反后配合base-turn/base+turn朝黑线方向纠偏。 */
    out->steering_error = -out->position;
    out->base_rpm = ctx->base_rpm;

    if (!line_visible) {
        /* 无线或帧无效：清除D项历史并保持左右轮同速直行。 */
        pid_pos_reset(&ctx->steering_pid);
        out->turn_rpm = 0;
    } else {
        out->turn_rpm = pid_pos_compute_error(&ctx->steering_pid,
                                              out->steering_error);
        /* 死区仅压制最终turn，PID仍维护连续的误差历史。 */
        if (LINE_TRACKING_DEADBAND > 0 &&
            out->position < LINE_TRACKING_DEADBAND &&
            out->position > -LINE_TRACKING_DEADBAND) {
            out->turn_rpm = 0;
        }
    }
    /* 差速合成：turn>0时右轮更快，车辆向左纠偏。 */
    out->left_target_rpm = util_clamp_i64_to_i32(
        (int64_t)out->base_rpm - out->turn_rpm);
    out->right_target_rpm = util_clamp_i64_to_i32(
        (int64_t)out->base_rpm + out->turn_rpm);
}
