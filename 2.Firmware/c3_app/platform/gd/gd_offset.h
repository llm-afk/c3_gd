#pragma once
#include "gd_plan.h"

// Alternate ADC0 between the spare phase and its normal input.
// ADC1 keeps its normal input. Restore the normal pair on the second tick.
#ifdef GD_SCOPE_A
enum { GD_SPARE=REBUILD_A, GD_PRIMARY=REBUILD_B, GD_FIXED=REBUILD_C };
#else
enum { GD_SPARE=REBUILD_C, GD_PRIMARY=REBUILD_A, GD_FIXED=REBUILD_B };
#endif

// Require all three phases to be clear across the whole scan, on both PWM periods.
static inline bool gd_three_phase_window(axis_pwm_duty_t duty)
{
    const float limit = (GD_TOP - GD_PAIR_GUARD - 1.f) / GD_TOP;
    return duty.duty_a >= 0 && duty.duty_a <= limit &&
           duty.duty_b >= 0 && duty.duty_b <= limit &&
           duty.duty_c >= 0 && duty.duty_c <= limit;
}

// The third phase is sampled once. gd_pair_read repeats its code in last.
static inline axis_phase_current_t gd_three_phase_current(axis_phase_current_t first,
                                                          axis_phase_current_t last)
{
    const float a = .5f * (first.ia + last.ia);
    const float b = .5f * (first.ib + last.ib);
    const float c = .5f * (first.ic + last.ic);
    const float common = (a + b + c) * (1.f / 3.f);
    return (axis_phase_current_t){a - common, b - common, c - common};
}

void gd_offset_select(bool spare);
bool gd_pair_read(axis_phase_current_t *out, axis_rebuild_t missing);

static inline void gd_offset_merge(axis_phase_current_t *group, bool spare,
                                   axis_phase_current_t first, axis_phase_current_t last)
{
    // Only use channels with two independent conversions. Never reconstruct a zero.
    if (spare) {
#ifdef GD_SCOPE_A
        group->ia=.5f*(first.ia+last.ia);
#else
        group->ic=.5f*(first.ic+last.ic);
#endif
    } else {
#ifdef GD_SCOPE_A
        group->ib=.5f*(first.ib+last.ib);
        group->ic=.5f*(first.ic+last.ic);
#else
        group->ia=.5f*(first.ia+last.ia);
        group->ib=.5f*(first.ib+last.ib);
#endif
    }
}
