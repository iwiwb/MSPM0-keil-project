/**
 * @file    distance_control.c
 * @brief   距离控制纯算法核心实现：匀速行驶 + 到点制动。
 *
 * @details 不依赖 FreeRTOS/编码器驱动/TB6612，仅做纯运算与状态机维护。
 *          调用方（distance_service）负责：
 *            - 周期性读取速度环状态快照中的累计计数，计算平均计数传入；
 *            - 取输出的左右轮 RPM 下发速度环；
 *            - update 返回 true 时由速度环的 (0,0) 目标触发制动。
 */
#include "control/distance_control.h"
#include "common/util.h"
#include <stddef.h>

void distance_control_init(distance_control_t *ctx)
{
    if (ctx == NULL) {
        return;
    }
    distance_control_t init = {0};
    init.state = DIST_STATE_IDLE;
    *ctx = init;
}

void distance_control_start(distance_control_t *ctx,
                            int32_t target_counts,
                            int32_t cruise_rpm,
                            int32_t brake_margin,
                            int32_t current_avg)
{
    if (ctx == NULL) {
        return;
    }

    ctx->target_counts  = util_abs_i32(target_counts);
    ctx->cruise_rpm     = cruise_rpm;
    ctx->brake_margin   = (brake_margin < 0) ? 0 : brake_margin;
    ctx->start_avg      = current_avg;
    ctx->travelled      = 0;
    ctx->remaining      = ctx->target_counts;

    /* 巡航速度为 0 或目标为 0 视为无效，保持 IDLE。 */
    if (cruise_rpm == 0 || ctx->target_counts == 0) {
        ctx->state = DIST_STATE_IDLE;
        return;
    }

    /* brake_margin >= target_counts：无法行驶，直接到达。 */
    if (ctx->brake_margin >= ctx->target_counts) {
        ctx->state = DIST_STATE_REACHED;
        return;
    }

    ctx->state = DIST_STATE_DRIVING;
}

bool distance_control_update(distance_control_t *ctx,
                             int32_t current_avg,
                             int32_t *out_left_rpm,
                             int32_t *out_right_rpm)
{
    if (ctx == NULL) {
        if (out_left_rpm != NULL)  { *out_left_rpm  = 0; }
        if (out_right_rpm != NULL) { *out_right_rpm = 0; }
        return false;
    }

    if (out_left_rpm != NULL)  { *out_left_rpm  = 0; }
    if (out_right_rpm != NULL) { *out_right_rpm = 0; }

    if (ctx->state == DIST_STATE_IDLE || ctx->state == DIST_STATE_REACHED) {
        return false;
    }

    /* 行驶距离 = 当前平均计数 - 启动基准，取绝对值。 */
    int32_t travelled = util_abs_i32(current_avg - ctx->start_avg);
    ctx->travelled = travelled;

    /* 触发点：target - brake_margin；margin 已保证 < target，故 trigger > 0。 */
    int32_t trigger = ctx->target_counts - ctx->brake_margin;
    if (travelled >= trigger) {
        ctx->state     = DIST_STATE_REACHED;
        ctx->remaining = 0;
        return true;   /* 状态变化，调用方据此制动 */
    }

    ctx->remaining = ctx->target_counts - travelled;

    /* 匀速下发：直行，左右轮同速同向。 */
    if (out_left_rpm != NULL)  { *out_left_rpm  = ctx->cruise_rpm; }
    if (out_right_rpm != NULL) { *out_right_rpm = ctx->cruise_rpm; }
    return false;
}

void distance_control_abort(distance_control_t *ctx)
{
    if (ctx == NULL) {
        return;
    }
    ctx->state     = DIST_STATE_REACHED;
    ctx->remaining = 0;
}

bool distance_control_is_active(const distance_control_t *ctx)
{
    return (ctx != NULL && ctx->state == DIST_STATE_DRIVING);
}

bool distance_control_is_reached(const distance_control_t *ctx)
{
    return (ctx != NULL && ctx->state == DIST_STATE_REACHED);
}
