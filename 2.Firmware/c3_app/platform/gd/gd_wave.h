#pragma once
#include "axis_misc.h"
#include "axis_timing.h"
#include <math.h>


#include <stdbool.h>

typedef struct {
#ifdef GD_ID_DRAG
    float id_a, hz, trip;
#else
    float voltage, hz, trip;
#endif
    unsigned ramp, hold, sweep;
} profile_t;
typedef struct {
    unsigned tick;
    float turns;
    bool ended;
} sweep_t;
typedef struct {
    uint16_t a,b,c;
    unsigned fresh;
    uint16_t phase;
    float amplitude;
    bool request_pwm;
    axis_pwm_duty_t duty;
} record_t;

#ifdef GD_ID_DRAG
// Quintic smoothstep: velocity and acceleration of the profile vanish at both ends.
static float drag_s(float x)
{
    if (x>=1.f) return 1.f;
    if (x<=0.f) return 0.f;
    if (x>.5f) {
        x=1.f-x;
        return 1.f-x*x*x*(10.f+x*(6.f*x-15.f));
    }
    return x*x*x*(10.f+x*(6.f*x-15.f));
}
#endif

// Mechanical data are log outputs only. Caller must explicitly re-arm a new run.
static inline void step(sweep_t *s,const profile_t *p,bool run,bool protections_ok,
                 float bus,float peak,record_t *row)
{
    row->request_pwm=false;
    row->duty=(axis_pwm_duty_t){0};
    if (s->ended || !run || !protections_ok || !isfinite(bus) || !(bus>0) ||
        !isfinite(peak) || !(peak>=0 && peak<p->trip) || !isfinite(p->trip) ||
#ifdef GD_ID_DRAG
        !(p->id_a>0 && p->id_a<=50.f && p->id_a<=p->trip) ||
#else
        !(p->voltage>0 && p->voltage<bus*AXIS_INV_SQRT3_F) ||
#endif
        !(fabsf(p->hz)>0 && fabsf(p->hz)<AXIS_FAST_HZ/2) ||
        !p->ramp || !p->sweep || s->tick>=2ull*p->ramp+p->hold+p->sweep) {
        s->ended=true;
        return;
    }
    unsigned t=s->tick++;
    float amp=1;
    if(t<p->ramp) amp=(float)t/p->ramp;
    else if(t-p->ramp>=p->hold) {
        unsigned k=t-p->ramp-p->hold;
        if(k<p->sweep) {
            float slope=fminf(1.f,(float)(k+1)/p->ramp);
            slope=fminf(slope,(float)(p->sweep-k)/p->ramp);
#ifdef GD_ID_DRAG
            slope=drag_s(slope);
#endif
            s->turns+=p->hz*slope*AXIS_FAST_DT;
            s->turns-=floorf(s->turns);
        } else amp=1.f-(float)(k-p->sweep+1)/p->ramp;
    }
#ifdef GD_SLOW_RAMP
    // Nominal 10 s cruise: hold initial voltage for 2 s, ramp over 6 s, hold for 2 s.
    const unsigned start=2*p->ramp+p->hold+2*AXIS_FAST_HZ;
    float progress=t<=start ? 0.f : fminf(1.f,(t-start)/(6.f*AXIS_FAST_HZ));
#ifdef GD_RAMP300
    amp*= (1.f + progress)*.5f;
#else
    amp*= (2.f + progress)/3.f;
#endif
#endif
    row->phase=(uint16_t)(65536.f*s->turns);
#ifdef GD_ID_DRAG
    row->amplitude=drag_s(amp)*p->id_a;
#else
    row->amplitude=amp*p->voltage;
    row->duty=axis_svpwm((axis_dq_t){amp*p->voltage/bus,0},axis_sincos(row->phase));
#endif
    row->request_pwm=true;
}
