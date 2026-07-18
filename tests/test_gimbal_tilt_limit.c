#include <assert.h>
#include <stdio.h>
#include "control/gimbal_tilt_limit.h"

static void test_boundaries(void)
{
    assert(gimbal_tilt_mechanical_is_safe(0));
    assert(gimbal_tilt_mechanical_is_safe(2200));
    assert(!gimbal_tilt_mechanical_is_safe(2201));
    assert(!gimbal_tilt_mechanical_is_safe(2300));
    assert(!gimbal_tilt_mechanical_is_safe(3200));
    assert(!gimbal_tilt_mechanical_is_safe(3299));
    assert(gimbal_tilt_mechanical_is_safe(3300));
    assert(gimbal_tilt_mechanical_is_safe(3599));
    assert(!gimbal_tilt_mechanical_is_safe(3600));
}

static void test_unwrap_and_mapping(void)
{
    gimbal_tilt_limit_t limit = {0};
    assert(gimbal_tilt_limit_init(&limit, 0, 0));
    assert(limit.safe_min_total_deg10 == -300);
    assert(limit.safe_max_total_deg10 == 2200);
    assert(gimbal_tilt_mapping_is_consistent(&limit, 0, 0, 0));
    assert(gimbal_tilt_mapping_is_consistent(&limit, 18, 18, 0));
    assert(!gimbal_tilt_mapping_is_consistent(&limit, 100, 0, 50));

    gimbal_tilt_limit_t wrapped = {0};
    assert(gimbal_tilt_limit_init(&wrapped, 3500, 100));
    assert(wrapped.safe_min_total_deg10 == -100);
    assert(wrapped.safe_max_total_deg10 == 2400);
    assert(gimbal_tilt_mapping_is_consistent(&wrapped, 3518, 118, 0));

    gimbal_tilt_limit_t negative = {0};
    assert(gimbal_tilt_limit_init(&negative, 0, -3600));
    assert(negative.safe_min_total_deg10 == -3900);
    assert(negative.safe_max_total_deg10 == -1400);
    assert(gimbal_tilt_mapping_is_consistent(&negative, 0, -3600, 0));
}

static void test_integrator_and_clamp(void)
{
    gimbal_tilt_limit_t limit = {0};
    bool low = false, high = false;
    assert(gimbal_tilt_limit_init(&limit, 0, 0));

    /* 30RPM 在10ms内移动1.8°，即18deg10。 */
    assert(gimbal_tilt_limit_update(&limit, 30, &low, &high) == 18);
    assert(!low && !high);

    for (int i = 0; i < 200; ++i)
        (void)gimbal_tilt_limit_update(&limit, 600, &low, &high);
    assert(limit.target_q5 == (int64_t)limit.safe_max_total_deg10 * 5);
    assert(high);

    for (int i = 0; i < 300; ++i)
        (void)gimbal_tilt_limit_update(&limit, -600, &low, &high);
    assert(limit.target_q5 == (int64_t)limit.safe_min_total_deg10 * 5);
    assert(low);
}

int main(void)
{
    test_boundaries();
    test_unwrap_and_mapping();
    test_integrator_and_clamp();
    puts("gimbal_tilt_limit: all tests passed");
    return 0;
}
