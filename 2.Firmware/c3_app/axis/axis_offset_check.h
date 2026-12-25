#pragma once
#include <stdbool.h>
// Arguments are absolute maxima across all three phases in amperes.
// Keep the original per-sample limit outside GD. Never bypass the ADC watchdog.
static inline bool offset_peak_ok(float peak_a)
{
#ifdef C3_GD
    return peak_a <= 2.0f;
#else
    return peak_a <= 1.0f;
#endif
}
static inline bool offset_window_ok(float mean_peak, float std_peak)
{
#ifdef C3_GD
#ifdef GD_CONSOLE
    return mean_peak <= 2.0f && std_peak <= 2.0f;
#elif defined(GD_DYNAMIC_PAIR)
    return mean_peak <= 1.0f && std_peak <= 2.0f;
#else
    return mean_peak <= 1.0f && std_peak <= 0.60f;
#endif
#else
    (void)mean_peak; (void)std_peak;
    return true;
#endif
}
