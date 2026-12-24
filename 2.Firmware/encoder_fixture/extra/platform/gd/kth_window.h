#pragma once
#include "axis_timing.h"
#include "kth.h"

// One completed, non-overlapping second of angle frames. Each packed word
// is atomic on M4: [31:16] CRC failures, [15:0] CRC-checked frames.
// Header errors, missing frames and held values never enter the denominator.
_Static_assert(AXIS_FAST_HZ <= UINT16_MAX, "window counter width");
typedef struct {
    uint32_t number, packed[KTH_COUNT];
} kth_window_t;
extern volatile kth_window_t gd_kth_window;

static inline void kth_window_tick(const kth_sample_t *sample)
{
    static uint32_t ticks, last_good[KTH_COUNT], last_bad[KTH_COUNT];
    if (++ticks != AXIS_FAST_HZ) return;
    ticks = 0;
    for (unsigned i = 0; i < KTH_COUNT; ++i) {
        const kth_channel_t *ch = &sample->channel[i];
        uint32_t bad = ch->crc_errors - last_bad[i];
        uint32_t checked = ch->good - last_good[i] + bad;
        last_bad[i] = ch->crc_errors;
        last_good[i] = ch->good;
        gd_kth_window.packed[i] = (bad << 16) | checked;
    }
    ++gd_kth_window.number;
}

// Called from the SDO task, never from the current loop. Read 0x2615
// before/after a multi-word snapshot and retry if the window changed.
static inline uint32_t kth_window_word(unsigned idx)
{
    if (idx == 0x2615) return gd_kth_window.number;
    unsigned slot = idx - 0x2616;
    uint32_t pair = gd_kth_window.packed[slot % KTH_COUNT];
    uint32_t checked = pair & 0xffffu, bad = pair >> 16;
    if (slot >= 2*KTH_COUNT) return bad;
    if (slot >= KTH_COUNT) return checked;
    return checked ? (uint32_t)(((uint64_t)bad * 1000000u + checked/2u) / checked)
                   : UINT32_MAX;
}
