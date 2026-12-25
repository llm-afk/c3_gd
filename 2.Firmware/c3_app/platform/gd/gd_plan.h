#pragma once
#include "axis_sampling.h"
#include "axis_current_limits.h"
#include "axis_timing.h"
#include <stdint.h>
#include <stdbool.h>

// TIMER0 = 120 MHz. All timing values below are timer clocks.
#if defined(GD_CONSOLE) && defined(GD_FD6288_ONLY)
// GD V100 with FD6288Q. No additional TIMER0 dead time. Keep ADC guards.
enum { GD_DEAD=0 };
#else
enum { GD_DEAD=60 };
#endif
enum { GD_TOP=120000000u/(2u*AXIS_FAST_HZ), GD_ADVANCE=48, GD_GUARD=180, GD_COMMIT=400 };
#define GD_CODES_PER_A (4096.0f * 0.002f * 7.5f / 3.3f)

typedef struct {
    unsigned first, second, third;
    uint16_t cmp[3];
    bool paired;
} gd_plan_t;

static inline bool gd_window(float amps, uint16_t *low, uint16_t *high)
{
    // Reserve headroom near both rails. Never silently saturate an invalid setting.
    if (!(amps >= 1.f && amps <= GD_WATCHDOG_MAX_A)) return false;
    unsigned span = (unsigned)(amps * GD_CODES_PER_A);
    if (span >= 2047u) return false;
    *low = 2048u - span;
    *high = 2048u + span;
    return true;
}

// 20 MHz ADC, 13.5 + 12.5 clocks per rank. The last aperture is
// 3.90 us after the first. Reserve an extra 1 us for acquisition/trigger skew.
enum { GD_PAIR_GUARD=GD_GUARD+3*26*6+120 };
static inline uint32_t gd_pair_sequence(unsigned retained,unsigned pad)
{
    return (3u<<20)|retained|(pad<<5)|(retained<<10)|(retained<<15);
}

static inline bool gd_plan(axis_pwm_duty_t old, axis_pwm_duty_t next, gd_plan_t *p)
{
    const float duty[] = {next.duty_a, next.duty_b, next.duty_c};
    const float prev[] = {old.duty_a, old.duty_b, old.duty_c};
#ifdef GD_SCOPE_A
    p->third=REBUILD_A;
#else
    p->third = axis_next_rebuild(old, next);
#endif
    p->first = p->third == 0 ? 1 : 0;
    p->second = p->third == 2 ? 1 : 2;
    p->paired=true;
    for (unsigned i=0; i<3; i++) {
        if (!(duty[i]>=0 && duty[i]<=1 && prev[i]>=0 && prev[i]<=1)) return false;
        p->cmp[i] = (uint16_t)(duty[i]*GD_TOP + 0.5f);
        if (i!=p->third && (p->cmp[i]>GD_TOP-GD_PAIR_GUARD ||
                            prev[i]*GD_TOP>GD_TOP-GD_PAIR_GUARD)) p->paired=false;
        if (i!=p->third && (p->cmp[i]>GD_TOP-GD_GUARD ||
                            prev[i]*GD_TOP>GD_TOP-GD_GUARD)) return false;
    }
    return true;
}

// Two conversions per ADC. Never connect the same input to both ADCs at once.
static inline uint32_t gd_sequence(unsigned first, unsigned second)
{
    return (1u<<20) | (first<<10) | (second<<15);
}
