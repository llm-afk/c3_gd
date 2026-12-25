#pragma once
// 10 kHz sampling, one pole with digital -3 dB corner at 100 Hz.
typedef struct { float counts; unsigned seeded; } fixture_lpf_t;
static inline float fixture_lpf_step(fixture_lpf_t *s, unsigned adc)
{
    if (!s->seeded) {
        s->counts = (float)adc;
        s->seeded = 1;
    } else {
        s->counts += 0.06087923f * ((float)adc - s->counts);
    }
    return s->counts;
}
