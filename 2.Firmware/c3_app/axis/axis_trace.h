#pragma once
#include <stdint.h>
#include "axis_timing.h"
#include <stdatomic.h>

// Single ISR writer. Each published prefix is immutable until the next run.
// Epoch protects a page against restart during the CAN task's copy.
typedef struct {
    _Atomic unsigned epoch, meta;
    _Atomic float result[4];
} axis_trace_t;

#ifdef C3_GD
enum { IDENT_DECIMATION = AXIS_FAST_HZ / 250u }; // 250 Hz, same 2.56 s trace duration
#else
enum { IDENT_DECIMATION = 10 };
#endif
#ifdef GD_CONSOLE
void gd_cal_ping(void);
enum { CAL_SAMPLES = 640,
#else
enum { CAL_SAMPLES = 576,
#endif
 IDENT_SAMPLES = (AXIS_FAST_HZ / 100u) * 256u / IDENT_DECIMATION };
extern axis_trace_t cal_trace, ident_trace;
extern _Atomic unsigned cal_points[CAL_SAMPLES], ident_points[IDENT_SAMPLES];

static inline void trace_begin(axis_trace_t *t)
{
    atomic_fetch_add(&t->epoch, 1);
    atomic_store(&t->meta, 0);
    for (unsigned i=0; i<4; i++) atomic_store_explicit(&t->result[i], 0, memory_order_relaxed);
    atomic_fetch_add(&t->epoch, 1);
}

static inline void trace_publish(axis_trace_t *t, unsigned count, unsigned phase, unsigned error)
{
    atomic_store_explicit(&t->meta, count | (phase << 16) | (error << 24), memory_order_release);
}
