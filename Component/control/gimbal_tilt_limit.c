/**
 * @file    gimbal_tilt_limit.c
 * @brief   俯仰机械角安全限制纯算法实现
 */
#include "control/gimbal_tilt_limit.h"
#include <stddef.h>
#include <limits.h>

static int32_t mod3600(int64_t value)
{
    int32_t result = (int32_t)(value % 3600);
    return result < 0 ? result + 3600 : result;
}

bool gimbal_tilt_mechanical_is_safe(uint16_t mechanical_deg10)
{
    if (mechanical_deg10 >= 3600U) return false;
    return mechanical_deg10 >= GIMBAL_TILT_SAFE_HIGH_START_DEG10 ||
           mechanical_deg10 <= GIMBAL_TILT_SAFE_LOW_END_DEG10;
}

bool gimbal_tilt_limit_init(gimbal_tilt_limit_t *limit,
                            uint16_t mechanical_deg10,
                            int32_t total_deg10)
{
    if (limit == NULL ||
        !gimbal_tilt_mechanical_is_safe(mechanical_deg10)) {
        return false;
    }

    int32_t safe_offset;
    if (mechanical_deg10 >= GIMBAL_TILT_SAFE_HIGH_START_DEG10) {
        safe_offset = (int32_t)mechanical_deg10 -
                      GIMBAL_TILT_SAFE_HIGH_START_DEG10;
    } else {
        /* 330°→360° 为300deg10，再接 0°→当前角。 */
        safe_offset = 300 + (int32_t)mechanical_deg10;
    }

    int64_t safe_min = (int64_t)total_deg10 - safe_offset;
    int64_t safe_max = safe_min + GIMBAL_TILT_SAFE_ARC_DEG10;
    if (safe_min < INT32_MIN || safe_max > INT32_MAX) {
        return false;
    }

    limit->safe_min_total_deg10 = (int32_t)safe_min;
    limit->safe_max_total_deg10 = (int32_t)safe_max;
    limit->target_q5 = (int64_t)total_deg10 * 5;
    limit->mapping_offset_deg10 =
        (uint16_t)mod3600((int64_t)mechanical_deg10 -
                          mod3600(total_deg10));
    limit->initialized = true;
    return true;
}

bool gimbal_tilt_total_is_safe(const gimbal_tilt_limit_t *limit,
                               int32_t total_deg10)
{
    return limit != NULL && limit->initialized &&
           total_deg10 >= limit->safe_min_total_deg10 &&
           total_deg10 <= limit->safe_max_total_deg10;
}

bool gimbal_tilt_mapping_is_consistent(const gimbal_tilt_limit_t *limit,
                                       uint16_t mechanical_deg10,
                                       int32_t total_deg10,
                                       uint16_t tolerance_deg10)
{
    if (limit == NULL || !limit->initialized || mechanical_deg10 >= 3600U) {
        return false;
    }
    uint16_t predicted = (uint16_t)mod3600(
        (int64_t)total_deg10 + limit->mapping_offset_deg10);
    return gimbal_tilt_circular_diff_deg10(predicted, mechanical_deg10) <=
           tolerance_deg10;
}

int32_t gimbal_tilt_limit_update(gimbal_tilt_limit_t *limit,
                                 int16_t requested_rpm,
                                 bool *hit_low, bool *hit_high)
{
    if (hit_low != NULL) *hit_low = false;
    if (hit_high != NULL) *hit_high = false;
    if (limit == NULL || !limit->initialized) return 0;

    int32_t rpm = requested_rpm;
    if (rpm > GIMBAL_TILT_POSITION_MAX_RPM)
        rpm = GIMBAL_TILT_POSITION_MAX_RPM;
    if (rpm < -GIMBAL_TILT_POSITION_MAX_RPM)
        rpm = -GIMBAL_TILT_POSITION_MAX_RPM;

    /* 10ms: rpm×3600deg10/60000ms×10ms = rpm×3/5 deg10。 */
    int64_t next_q5 = limit->target_q5 + (int64_t)rpm * 3;
    int64_t min_q5 = (int64_t)limit->safe_min_total_deg10 * 5;
    int64_t max_q5 = (int64_t)limit->safe_max_total_deg10 * 5;
    if (next_q5 < min_q5) {
        next_q5 = min_q5;
        if (hit_low != NULL) *hit_low = true;
    }
    if (next_q5 > max_q5) {
        next_q5 = max_q5;
        if (hit_high != NULL) *hit_high = true;
    }
    limit->target_q5 = next_q5;

    int64_t rounded = next_q5 >= 0 ? (next_q5 + 2) / 5
                                   : (next_q5 - 2) / 5;
    if (rounded < limit->safe_min_total_deg10)
        rounded = limit->safe_min_total_deg10;
    if (rounded > limit->safe_max_total_deg10)
        rounded = limit->safe_max_total_deg10;
    return (int32_t)rounded;
}

uint16_t gimbal_tilt_circular_diff_deg10(uint16_t a, uint16_t b)
{
    int32_t diff = (int32_t)a - (int32_t)b;
    if (diff < 0) diff = -diff;
    if (diff > 1800) diff = 3600 - diff;
    return (uint16_t)diff;
}
