#include "axis.h"
#include "axis_current_limits.h"
#include <math.h>

static bool positive(float x)
{
    return x > 0 && isfinite(x);
}

const axis_config_view_t axis_live_config = {
    .axis = &axis_cfg, .current = &axis_current_cfg, .encoder = &axis_encoder_cfg,
    .calib = &axis_encoder_calib_cfg, .ident = &axis_offline_ident_cfg,
    .resistance = &axis_resistance_cfg, .protection = &axis_protection_cfg,
};

bool axis_config_check(const axis_config_view_t *view)
{
    const axis_current_cfg_t *c = view->current;
#ifndef GD_VPROBE
    const axis_encoder_cfg_t *e = view->encoder;
    const axis_encoder_calib_cfg_t *a = view->calib;
#endif
    const axis_offline_ident_cfg_t *o = view->ident;
    const axis_resistance_cfg_t *r = view->resistance;
#ifndef GD_VPROBE
    return axis_torque_valid() && c->period_s == AXIS_FAST_DT && e->period_s == c->period_s &&
        a->kind == 1 && a->period_s == c->period_s && o->period_s == c->period_s &&
        e->pole_pairs >= 3 && a->pole_pairs == e->pole_pairs &&
        positive(e->gear_ratio) && e->pri_teeth && e->sec_teeth &&
        axis_encoder_table_valid(&e->table, e->pole_pairs) &&
        (e->sin2_counts*e->sin2_counts + e->cos2_counts*e->cos2_counts) *
            e->pole_pairs * e->pole_pairs <= (65536.f/24)*(65536.f/24) &&
        positive(e->pll_bw_hz) && e->pll_bw_hz < AXIS_FAST_HZ / 10 &&
#else
    return c->period_s == AXIS_FAST_DT && o->period_s == c->period_s &&
#endif
        positive(c->resistance_ohm) && positive(c->ld_h) && positive(c->lq_h) &&
        positive(c->flux_wb) && positive(c->id_bw_hz) && positive(c->iq_bw_hz) &&
#ifdef GD_CONSOLE
        c->ifc>=500 && c->ifc<=4000 &&
        c->vfc>=100 && c->vfc<=1000 &&
        c->mfc>=50 && c->mfc<=400 &&
        c->bfc>=50 && c->bfc<=400 &&
        c->dead_ns >= 0 && c->dead_ns <= 500 &&
        c->dead_enable <= 1 &&
#endif
        c->pwm_delay_s >= 0 && c->pwm_delay_s <= 2 * c->period_s &&
        c->modulation > 0 && c->modulation <= 1 &&
        c->current_limit_a > 0 && c->current_limit_a <= 100 &&
        view->axis->hw_overcurrent_a > c->current_limit_a && view->axis->hw_overcurrent_a <=
#ifdef C3_GD
        GD_WATCHDOG_MAX_A &&
#else
        130 &&
#endif
        positive(view->axis->mit_limit_nm) && view->axis->mit_reverse <= 1 &&
#ifndef GD_VPROBE
        positive(a->align_current_a) &&
        a->align_current_a <= c->current_limit_a && positive(a->scan_rad_s) &&
        positive(a->settle_s) && positive(a->ramp_s) && axis_encoder_calib_duration_ms(a) &&
#endif
        positive(o->current_limit_a) &&
        o->current_limit_a <= c->current_limit_a && positive(o->excitation_hz) &&
        axis_protection_config_valid(view->protection) && positive(r->min_current_a) &&
        positive(r->min_step_a) && r->winding_ref_ohm >= 0 && r->series_ohm >= 0 &&
        (r->winding_ref_ohm > 0 ? r->reference_c > -234.5f : r->series_ohm < c->resistance_ohm) &&
        isfinite(r->winding_ref_ohm + r->series_ohm + r->reference_c);
}

bool axis_config_valid(void)
{
    return axis_config_check(&axis_live_config);
}
