#include "axis_winding.h"

void axis_winding_update(axis_winding_t *state, const axis_resistance_output_t *r,
                         const axis_resistance_cfg_t *cfg, float nominal, float ntc)
{
    if (!r->valid) {
        state->valid = false;
        return;
    }
    if (!r->updated) return;

    const bool calibrated = cfg->winding_ref_ohm > 0;
    const float reference = calibrated ? cfg->winding_ref_ohm : nominal - cfg->series_ohm;
    const float ref_c = calibrated ? cfg->reference_c : 25;
    if (!(reference > 0 && ref_c > -234.5f)) {
        state->valid = false;
        return;
    }
    const float scale = (234.5f + ref_c) / reference;
    if (r->relative) {
        // 只在温度保护侧保留原先的热启动基准，不能由恒流反推绝对温度。
        if (r->new_hold) {
            state->anchor_c = ntc > 25 ? ntc : 25;
            if (state->valid && state->winding_c > state->anchor_c)
                state->anchor_c = state->winding_c;
        }
        if (!isfinite(ntc) || (!state->valid && !r->new_hold)) {
            state->valid = false;
            return;
        }
        state->winding_c = state->anchor_c + scale * r->delta_ohm;
    } else {
        state->winding_c = scale * (r->raw_ohm - cfg->series_ohm) - 234.5f;
    }
    state->valid = isfinite(state->winding_c) && state->winding_c > -234.5f;
}
