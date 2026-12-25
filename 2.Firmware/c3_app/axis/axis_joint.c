#include "axis_joint.h"
#include "axis_counts.h"
#include "axis_timing.h"
#include "axis_misc.h"

// Only the fast loop accesses this state. Hold through isolated corrupt frames.
// After a long outage the turn number is unknowable. Require a new origin.
static struct {
    int64_t counts;
    uint16_t last;
    unsigned stable, gap;
    bool seeded, lost;
} c;

// Separate critically damped PLL for the output-side C encoder. Its quantisation
// is coarser than the fused A/B rotor angle, so never use a raw delta as speed.
static float c_pll_phase, c_pll_velocity;
static float c_angle_pll(int delta, float bw, float dt, bool reset)
{
    if (reset) { c_pll_phase = c_pll_velocity = 0; return 0; }
    float z = AXIS_TWO_PI_F * bw * dt * 1.553774f;
    float g = 1.f / (1.f + .5f * z);
    c_pll_phase += (float)delta - c_pll_velocity;
    c_pll_velocity += (z * z * g * g) * c_pll_phase;
    c_pll_phase -= (2.f * z * g * g) * c_pll_phase;
    return c_pll_velocity;
}

static uint16_t oriented(uint16_t raw)
{
    return axis_encoder_cfg.sec_reverse ? (uint16_t)-raw : raw;
}

// Two consecutive 50 ms averages in the local, unwrapped C coordinate.
// A missing sample or an excursion invalidates the whole stationary window.
enum { ZERO_BLOCK = AXIS_FAST_HZ / 20 };
static struct {
    uint16_t anchor, previous, mean;
    unsigned samples;
    int sum;
    bool have_previous, ready;
} z;
static void zero_sample(uint16_t raw, float scale)
{
    if(!z.samples) z.anchor=raw;
    int dx=(int16_t)(raw-z.anchor);
    int recent=(int16_t)(raw-z.previous);
    if(dx>128 || dx< -128 || (z.have_previous && (recent>64 || recent< -64))){
        z.samples=z.sum=0;
        z.ready=z.have_previous=false;
        return;
    }
    z.sum+=dx;
    if(++z.samples!=ZERO_BLOCK)return;
    uint16_t mean=z.anchor+(z.sum+(z.sum>=0?ZERO_BLOCK/2:-ZERO_BLOCK/2))/ZERO_BLOCK;
    int drift=(int16_t)(mean-z.previous);
    float speed=drift*scale*20.f;
    z.ready=z.have_previous && speed>-.05f && speed<.05f;
    z.mean=z.previous+drift/2;
    z.previous=mean;
    z.have_previous=true;
    z.sum=0;z.samples=0;
}
bool axis_joint_stationary(void)
{
    int d=(int16_t)(c.last-z.mean);
    return c.seeded && !c.lost && !c.gap && z.ready && d>=-64 && d<=64;
}

static bool seeded;
static uint16_t prev;
static struct {
    int64_t counts;
    float origin;
    uint16_t last;
    unsigned gap;
    bool anchored, lost;
} rotor;

static void anchor_rotor(float position)
{
    rotor.origin=position;
    rotor.last=prev;
    rotor.counts=rotor.gap=0;
    rotor.anchored=true;
    rotor.lost=false;
}

void axis_joint_reset(void)
{
    seeded=rotor.anchored=rotor.lost=false;
    rotor.gap=0;
    z.samples=z.sum=0;z.ready=z.have_previous=false;
    c.counts=0;
    c.last=c.stable=c.gap=0;
    c.lost=c.seeded=false;
    c_pll_phase=c_pll_velocity=0;
    axis_encoder_output=(axis_encoder_output_t){0};
}

static void observe_c(void)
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
        z.samples=z.sum=0;z.ready=z.have_previous=false;
        if (!c.seeded) c.stable=0;
        else if (++c.gap>=32) {
            // Position and speed now come from C, so a long C outage cannot be
            // "re-anchored" to a single C turn without losing multi-turn position.
            c.lost=true;
            out->speed_rad_s=0;
        }
        return;
    }
    float scale=(AXIS_TWO_PI_F/65536.f)*cfg->sec_teeth/cfg->pri_teeth;
    c.last=raw;
    if (!c.seeded) {
        if (delta>512 || delta< -512) c.stable=0;
        if (++c.stable<16) return;
        c.counts=(int16_t)(raw-cfg->sec_zero);
        c.seeded=true;
        c_angle_pll(0,0,0,true);
    } else {
        c.counts+=delta;
        float dt=cfg->period_s*(c.gap+1);
        out->speed_rad_s=c_angle_pll(delta,cfg->pll_bw_hz,dt,false)*scale/dt;
    }
    c.gap=0;
    zero_sample(raw,scale);
    out->position_rad=axis_count_float(c.counts)*scale;
    f->sec_valid=true;
}

void axis_joint_step(void)
{
    observe_c();
    const axis_encoder_cfg_t *cfg=&axis_encoder_cfg;
    axis_encoder_fb_t *f=&axis_encoder_fb;
    axis_encoder_output_t *out=&axis_encoder_output;
    if(cfg->table.length!=128)return;

    if(!f->pri_valid || rotor.lost || c.lost || !(cfg->gear_ratio>0) || !cfg->pole_pairs){
        if(rotor.anchored && !rotor.lost && ++rotor.gap>=32) rotor.lost=true;
        f->pri_valid=false;
        out->speed_rad_s=0;
        return;
    }
    if(!rotor.anchored){
        if(!c.seeded){ f->pri_valid=false; return; }
        float scale=(AXIS_TWO_PI_F/65536.f)*cfg->sec_teeth/cfg->pri_teeth;
        anchor_rotor(axis_count_float(c.counts)*scale);
    }
    // Count corrected motor turns, including displacement across short gaps.
    int delta=(int16_t)(prev-rotor.last);
    int limit=512*(int)(rotor.gap+1);
    if(delta>limit || delta< -limit){
        rotor.lost=true;
        f->pri_valid=false;
        out->speed_rad_s=0;
        return;
    }
    rotor.counts+=delta;
    rotor.last=prev;
    rotor.gap=0;
    // Position and output speed are produced by C in observe_c(). The rotor
    // count here only tracks A/B continuity; theta_e/omega_e_rad_s stay A/B.
}

bool axis_joint_zero(const axis_encoder_fb_t *ref)
{
    if (!ref->sec_valid || !axis_encoder_fb.sec_valid || !c.seeded || c.lost) return false;
    if(!axis_joint_stationary())return false;
    int moved=(int16_t)(c.last-oriented(ref->sec_raw));
    if(moved>64 || moved< -64)return false;
    uint16_t origin=z.mean;
    int delta=(int16_t)(c.last-origin);
    if (delta>64 || delta< -64) return false;
    if(axis_encoder_cfg.table.length==128){
        if(!seeded || axis_encoder_fb.pair.fresh!=3)return false;
        anchor_rotor(0);
        delta=0;
    }
    axis_encoder_cfg.sec_zero=origin;
    c.counts=delta;
    axis_encoder_output.position_rad=delta*(AXIS_TWO_PI_F/65536.f)*
        axis_encoder_cfg.sec_teeth/axis_encoder_cfg.pri_teeth;
    return true;
}

// Critically damped second-order observer, same tuning as axis_encoder_refresh_pll.
// Residual phase and velocity are expressed in counts and counts/tick.
static float rotor_pll(int delta,float bw,float dt,bool reset)
{
    static float phase,velocity;
    if(reset){phase=velocity=0;return 0;}
    float z=AXIS_TWO_PI_F*bw*dt*1.553774f;
    float g=1.f/(1.f+.5f*z);
    phase+=(float)delta-velocity;
    velocity+=(z*z*g*g)*phase;
    phase-=(2.f*z*g*g)*phase;
    return velocity;
}
void gd_rotor_reset(void){ seeded=false; axis_encoder_output.omega_e_rad_s=0; }
bool gd_rotor_step(axis_encoder_fb_t *f)
{
    const axis_encoder_table_t *lut=&axis_encoder_cfg.table;
    if(f->pair.fresh!=3 || lut->length!=128){gd_rotor_reset();return false;}
    uint16_t a=axis_encoder_cfg.pri_reverse?-f->pair.a:f->pair.a;
    uint16_t b=(lut->reverse_b?-f->pair.b:f->pair.b)+lut->b_offset;
    int gap=(int16_t)(b-a);
    if(gap>1456 || gap< -1456){gd_rotor_reset();return false;}
    uint16_t raw=a+gap/2;
    f->pri_raw=axis_encoder_cfg.pri_reverse?-raw:raw;
    uint16_t corrected=axis_encoder_table_correct(lut,raw);
    int delta=(int16_t)(corrected-prev);
    prev=corrected;
    axis_encoder_output.theta_e=(uint16_t)((corrected-axis_encoder_cfg.electrical_zero)*axis_encoder_cfg.pole_pairs);
    if(!seeded){rotor_pll(0,0,0,true);seeded=true;return false;}
    if(delta>512 || delta< -512){gd_rotor_reset();return false;}
    float dt=axis_encoder_cfg.period_s;
    float velocity=rotor_pll(delta,axis_encoder_cfg.pll_bw_hz,dt,false);
    axis_encoder_output.omega_e_rad_s=velocity*(AXIS_TWO_PI_F/65536.f)*axis_encoder_cfg.pole_pairs/dt;
    return true;
}
