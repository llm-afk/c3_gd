#ifndef AXIS_SAMPLING_H
#define AXIS_SAMPLING_H

#include "axis_misc.h"

typedef enum { REBUILD_A, REBUILD_B, REBUILD_C } axis_rebuild_t;

// Center-aligned high-side PWM, simultaneous ADC trigger at the crest.
// For each leg the closest edge is half_period * (1 - max(old, new)).
// Equal margins prefer retaining A and B. No other leg's edges enter a score.
static inline axis_rebuild_t axis_next_rebuild(axis_pwm_duty_t old, axis_pwm_duty_t next)
{
    float a = old.duty_a > next.duty_a ? old.duty_a : next.duty_a;
    float b = old.duty_b > next.duty_b ? old.duty_b : next.duty_b;
    float c = old.duty_c > next.duty_c ? old.duty_c : next.duty_c;
    if (c >= a && c >= b) return REBUILD_C;
    return b >= a ? REBUILD_B : REBUILD_A;
}

static inline void axis_reconstruct(axis_phase_current_t *i, axis_rebuild_t phase)
{
    if (phase == REBUILD_A) i->ia = -(i->ib + i->ic);
    else if (phase == REBUILD_B) i->ib = -(i->ia + i->ic);
    else i->ic = -(i->ia + i->ib);
}
#endif
