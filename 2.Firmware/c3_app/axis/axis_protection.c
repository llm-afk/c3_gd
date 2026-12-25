#include "axis_protection.h"
#include <math.h>

axis_protection_fb_t axis_protection_fb;
axis_protection_output_t axis_protection_output;

bool axis_protection_config_valid(const axis_protection_cfg_t *c)
{
    return c->motor_trip_c > 0 && c->motor_trip_c <= 150 &&
           c->driver_trip_c > 0 && c->driver_trip_c <= 100 &&
           c->winding_trip_c > 0 && c->winding_trip_c <= 150 &&
           c->recovery_pct > 0 && c->recovery_pct < 100 &&
           c->vbus_low_v >= 20 && c->vbus_high_v <= 70 && c->vbus_low_v < c->vbus_high_v;
}

void axis_protection_init(void)
{
    axis_protection_output = (axis_protection_output_t){0};
}

// Keep each sensor latched independently. Invalid samples cannot release its trip.
static float release_c(float threshold)
{
    return threshold * axis_protection_cfg.recovery_pct / 100.0f;
}

static uint32_t ntc_trip(uint32_t active, float value, float threshold, axis_fault_t reason)
{
    const uint32_t bit = AXIS_FAULT_BIT(reason);
#ifdef GD_CONSOLE
    // Report invalid NTC via PDO sentinel. Never release a previous hot trip on loss.
    if (!isfinite(value)) return active;
#else
    if (!isfinite(value)) return active | AXIS_FAULT_BIT(AXIS_FAULT_NTC);
#endif
    if (value >= threshold) return active | bit;
    if (value <= release_c(threshold)) return active & ~bit;
    return active;
}

void axis_protection_loop(void)
{
    const axis_protection_cfg_t *c = &axis_protection_cfg;
    const axis_protection_fb_t *f = &axis_protection_fb;
    uint32_t active = axis_protection_output.active;
#ifndef GD_CONSOLE
    active &= ~AXIS_FAULT_BIT(AXIS_FAULT_NTC);
#endif
    active = ntc_trip(active, f->motor_c, c->motor_trip_c, AXIS_FAULT_TEMPERATURE);
    active = ntc_trip(active, f->driver_c, c->driver_trip_c, AXIS_FAULT_DRIVER_TEMP);
#if AXIS_WINDING_TRIP_ENABLED
    const uint32_t winding = AXIS_FAULT_BIT(AXIS_FAULT_WINDING_TEMP);
    const bool valid = f->winding_valid && isfinite(f->winding_c);
    if (valid && f->winding_c >= c->winding_trip_c) active |= winding;
    // No new resistance samples with the bridge off. Expiry alone cannot clear
    // the latch. Require both NTCs cool before permitting explicit software reset.
    if ((active & winding) && (!valid || f->winding_c < c->winding_trip_c) &&
        isfinite(f->motor_c) && isfinite(f->driver_c) &&
        f->motor_c <= release_c(c->motor_trip_c) &&
        f->driver_c <= release_c(c->driver_trip_c))
        active &= ~winding;
#endif
    axis_protection_output.active = active;
}
