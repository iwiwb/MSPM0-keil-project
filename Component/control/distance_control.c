/**
 * @file distance_control.c
 * @brief 编码器距离进度计算。
 */
#include "control/distance_control.h"
#include <limits.h>
#include <stddef.h>

void distance_control_init(distance_control_t *ctx)
{
    if (ctx == NULL) {
        return;
    }
    distance_control_t initial = {0};
    *ctx = initial;
}

void distance_control_start(distance_control_t *ctx,
                            int32_t target_counts,
                            int32_t current_average)
{
    if (ctx == NULL) {
        return;
    }

    /* 使用int64_t安全处理INT32_MIN取绝对值的边界情况。 */
    int64_t target = target_counts;
    if (target < 0) {
        target = -target;
    }
    if (target > INT32_MAX) {
        target = INT32_MAX;
    }

    /* current_average成为本次运行的零点，编码器无需每次物理清零。 */
    ctx->target_counts = (int32_t)target;
    ctx->start_average = current_average;
    ctx->travelled = 0;
    ctx->remaining = ctx->target_counts;
    ctx->active = ctx->target_counts > 0;
    ctx->reached = false;
}

bool distance_control_update(distance_control_t *ctx,
                             int32_t current_average)
{
    if (ctx == NULL || !ctx->active) {
        return false;
    }

    /* 只关心行驶距离大小，因此正转和反转计数都取绝对值。 */
    int64_t travelled = (int64_t)current_average - ctx->start_average;
    if (travelled < 0) {
        travelled = -travelled;
    }
    if (travelled > INT32_MAX) {
        travelled = INT32_MAX;
    }

    ctx->travelled = (int32_t)travelled;

    /* 不使用提前制动量：达到目标计数的当前周期才返回true。 */
    if (ctx->travelled >= ctx->target_counts) {
        ctx->remaining = 0;
        ctx->active = false;
        ctx->reached = true;
        return true;
    }

    ctx->remaining = ctx->target_counts - ctx->travelled;
    return false;
}
