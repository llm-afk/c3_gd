#pragma once
#include "kth_window.h"

// Diagnostic capture only. Start with the first flat-top sample, stop
// on the first non-hold sample. Never append across separate activations.
typedef struct {
    uint32_t count;
    uint32_t packed[5][KTH_COUNT];
    uint32_t ticks, good[KTH_COUNT], bad[KTH_COUNT];
    bool ended;
} kth_hold_t;

static inline void kth_hold_tick(volatile kth_hold_t *h, const kth_sample_t *s, bool hold)
{
    if (h->ended || h->count == 5) return;
    if (!hold) {
        if (h->ticks || h->count) h->ended = true;
        return;
    }
    for (unsigned i=0; i<KTH_COUNT; ++i) {
        if (s->channel[i].status == KTH_OK) ++h->good[i];
        if (s->channel[i].status == KTH_CRC) ++h->bad[i];
    }
    if (++h->ticks == AXIS_FAST_HZ) {
        unsigned n=h->count;
        for (unsigned i=0; i<KTH_COUNT; ++i) {
            h->packed[n][i]=(h->bad[i]<<16) | (h->good[i]+h->bad[i]);
            h->good[i]=h->bad[i]=0;
        }
        h->ticks=0;
        h->count=n+1;
    }
}
