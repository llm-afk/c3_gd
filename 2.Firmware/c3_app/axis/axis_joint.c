#include "axis_joint.h"
#include "axis_counts.h"
#include "axis_misc.h"

// Only the fast loop accesses this state. Hold through isolated corrupt frames.
// After a long outage the turn number is unknowable. Require a new origin.
static struct {
    int64_t counts;
    uint16_t last;
    unsigned stable, gap;
    bool seeded, lost;
} c;

static uint16_t oriented(uint16_t raw)
{
    return axis_encoder_cfg.sec_reverse ? (uint16_t)-raw : raw;
}

void axis_joint_reset(void)
{
    c.counts=0;
    c.last=c.stable=c.gap=0;
    c.lost=c.seeded=false;
    axis_encoder_output=(axis_encoder_output_t){0};
}

void axis_joint_step(void)
{
    axis_encoder_fb_t *f=&axis_encoder_fb;
    axis_encoder_output_t *out=&axis_encoder_output;
    const axis_encoder_cfg_t *cfg=&axis_encoder_cfg;
    bool fresh=f->sec_valid && f->pair.secondary_fresh;
    f->sec_valid=false;
    if (c.lost || !cfg->pri_teeth || !cfg->sec_teeth) return;
    uint16_t raw=oriented(f->sec_raw);
    int delta=(int16_t)(raw-c.last);
    // 10 kHz. Reject isolated jumps over 2.81 degrees per C sample.
    if (!fresh || (c.seeded && (delta>512 || delta< -512))) {
        if (!c.seeded) c.stable=0;
        else if (++c.gap>=32) { c.lost=true; out->speed_rad_s=0; }
        return;
    }
    float scale=(AXIS_TWO_PI_F/65536.f)*cfg->sec_teeth/cfg->pri_teeth;
    c.last=raw;
    if (!c.seeded) {
        if (delta>512 || delta< -512) c.stable=0;
        if (++c.stable<16) return;
        c.counts=(int16_t)(raw-cfg->sec_zero);
        c.seeded=true;
    } else {
        c.counts+=delta;
        float dt=cfg->period_s*(c.gap+1);
        float gain=AXIS_TWO_PI_F*cfg->pll_bw_hz*dt;
        out->speed_rad_s+=(delta*scale/dt-out->speed_rad_s)*(gain/(1.f+gain));
    }
    c.gap=0;
    out->position_rad=axis_count_float(c.counts)*scale;
    f->sec_valid=true;
}

bool axis_joint_zero(const axis_encoder_fb_t *ref)
{
    if (!ref->sec_valid || !axis_encoder_fb.sec_valid || !c.seeded || c.lost) return false;
    uint16_t origin=oriented(ref->sec_raw);
    int delta=(int16_t)(c.last-origin);
    if (delta>64 || delta< -64) return false;
    axis_encoder_cfg.sec_zero=origin;
    c.counts=delta;
    axis_encoder_output.position_rad=delta*(AXIS_TWO_PI_F/65536.f)*
        axis_encoder_cfg.sec_teeth/axis_encoder_cfg.pri_teeth;
    return true;
}
