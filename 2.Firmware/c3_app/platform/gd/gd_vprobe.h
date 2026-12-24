// Fixed stator axes. No current PI, encoder, or persistent parameter writes.
// 10 kHz, 1 s. Two symmetric DC levels and repeated 500 Hz injections.
#pragma once
#include "gd_wave.h"
_Static_assert(AXIS_FAST_HZ==10000,"probe timing");
typedef struct { float d,q; unsigned count; } vbin_t;
volatile vbin_t gd_vbins[84];
static float smooth_v(float x) {
    x=axis_clamp(x,0.f,1.f);
    return x*x*(3.f-2.f*x);
}
static bool probe_step(unsigned k,float bus,axis_phase_current_t current,record_t *r)
{
    if (k>=10000 || !isfinite(bus) || bus<20 || bus>40 ||
        !isfinite(current.ia+current.ib+current.ic)) return false;
    float u=.85f*smooth_v(k/1999.f),v=0;
    int bin=-1;
    if (k>=2000 && k<4400) {
        unsigned m=k-2000, n=m/600, t=m%600;
        const float levels[]={.85f,.85f,.50f,.50f,.85f};
        u=levels[n]+(levels[n+1]-levels[n])*smooth_v(t/149.f);
        if (t>=300) bin=n;
    } else if (k>=4400 && k<4600) {
        u=.85f-.15f*smooth_v((k-4400)/199.f);
    } else if (k>=4600 && k<8600) {
        unsigned m=k-4600, n=m/1000, t=m%1000;
        float ac=.30f*axis_sincos((t%20)*65536u/20).sin*
            smooth_v(t/100.f)*smooth_v((999-t)/100.f);
        u=.70f;
        if(n%2) v=ac; else u+=ac;
        if(t>=200 && t<900) bin=4+n*20+t%20;
    } else if(k>=8600) u=.70f*smooth_v((9999-k)/1399.f);
#ifdef GD_FLUX_PROBE
    u*=GD_FLUX_PERCENT*.01f;
    v*=GD_FLUX_PERCENT*.01f;
#endif
    if (bin>=0) {
        axis_dq_t i=axis_abc_to_dq(current,(axis_sincos_t){.cos=1});
        gd_vbins[bin].d+=i.d;
        gd_vbins[bin].q+=i.q;
        ++gd_vbins[bin].count;
    }
    r->duty=axis_svpwm((axis_dq_t){u/bus,v/bus},(axis_sincos_t){.cos=1});
    r->request_pwm=true;
    r->amplitude=u;
    return true;
}
