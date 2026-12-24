#pragma once
#include "axis_current_loop.h"
// Relative to the imposed field. The rotor may slip, so no speed-based feedforward.
static bool drag_control(record_t *r, unsigned *bad_ticks)
{
    axis_current_fb.theta_e=r->phase;
    axis_current_fb.omega_e_rad_s=0.f;
    axis_current_cmd=(axis_current_cmd_t){r->amplitude,0.f};
    axis_current_loop();
    const axis_dq_t v=axis_current_voltage_v, i=axis_current_measured_a;
    if (!isfinite(v.d) || !isfinite(v.q) || !isfinite(i.d) || !isfinite(i.q))
        return false;
    // Persistent tracking failure, including reversed feedback or a missing phase.
    const float e=r->amplitude-i.d;
    *bad_ticks=(e*e+i.q*i.q>2.25f) ? *bad_ticks+1 : 0;
    r->duty=axis_current_output;
    return *bad_ticks<AXIS_FAST_HZ/50;
}
