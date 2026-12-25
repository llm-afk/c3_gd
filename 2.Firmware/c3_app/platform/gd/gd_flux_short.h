// FLP6 test profile. Symmetric signed frequency, no encoder inputs.
// Commanded angle returns to the alignment axis. Mechanical return is NOT guaranteed.
#pragma once
enum {
    FIXED=11600, BLEND=1000, RAMP=2000, WAIT=500, PERIOD_E=2000,
    DWELL=WAIT+PERIOD_E, FORWARD=BLEND+RAMP, TURN=FORWARD+DWELL,
    REVERSE=TURN+2*RAMP, STOP_AT=REVERSE+DWELL,
    FLUX_TICKS=FIXED+(STOP_AT+RAMP)*GD_FLUX_DIV
};
_Static_assert(GD_FLUX_PERCENT>=40 && GD_FLUX_PERCENT<=100,"probe amplitude");
_Static_assert(GD_FLUX_DIV>=1 && GD_FLUX_DIV<=4,"probe time scale");
typedef struct {float d,q,energy; uint32_t n;} flux_bin_t;
_Static_assert(sizeof(flux_bin_t)==16,"flux file ABI");
volatile flux_bin_t gd_flux_bins[4];
volatile uint32_t gd_flux_complete;
#ifdef GD_CONSOLE
static float flux_voltage;
#else
static const float flux_voltage=1.05f;
#endif
static bool flux_step(unsigned tick,float bus,axis_phase_current_t i,record_t *r)
{
    static uint32_t phi;
    static float sum_d,sum_q;
    if (!tick) { phi=0; sum_d=0; sum_q=0; }
    // Reuse all FLP5 static samples. Blend from the last DC bias directly.
    if(tick<FIXED) return probe_step(tick<2000 ? tick : tick<5000 ? 1999 : tick-3000,bus,i,r);
    if(tick>=FLUX_TICKS || !isfinite(bus) || bus<20 || bus>40 ||
       !isfinite(i.ia+i.ib+i.ic)) return false;
    unsigned k=(tick-FIXED)/GD_FLUX_DIV, sub=(tick-FIXED)%GD_FLUX_DIV;
    float u=flux_voltage,hz=0;
    if(k<BLEND) u=.70f+(flux_voltage-.70f)*smooth_v((float)k/(BLEND-1));
    else if(k<FORWARD) hz=5*smooth_v((float)(k-BLEND)/(RAMP-1));
    else if(k<TURN) hz=5;
    else if(k<REVERSE) hz=5-10*smooth_v((float)(k-TURN)/(2*RAMP-1));
    else if(k<STOP_AT) hz=-5;
    else {
        hz=-5*smooth_v((float)(STOP_AT+RAMP-1-k)/(RAMP-1));
        u*=-hz*.2f;
    }
    hz/=GD_FLUX_DIV;
    u*=GD_FLUX_PERCENT*.01f;
    float inc=hz*(4294967296.f/AXIS_FAST_HZ);
    phi+=(uint32_t)(int32_t)(inc+(inc>=0?.5f:-.5f));
    r->phase=phi>>16;
    axis_sincos_t sc=axis_sincos(r->phase);
    r->duty=axis_svpwm((axis_dq_t){u/bus,0},sc);
    r->request_pwm=true;
    r->amplitude=u;
    axis_dq_t dq=axis_abc_to_dq(i,sc);
    if(k>=FORWARD-1000 && k<FORWARD) {
        sum_d+=dq.d; sum_q+=dq.q;
        if(k==FORWARD-1 && sub+1==GD_FLUX_DIV &&
           !(sum_d>300.f*GD_FLUX_DIV && -sum_q>.09f*sum_d)) return false;
    }
    int reverse=k>=REVERSE;
    unsigned start=(reverse?REVERSE:FORWARD)+WAIT;
    if(k>=start && k<start+PERIOD_E) {
        volatile flux_bin_t *b=&gd_flux_bins[2*reverse+(k-start)/(PERIOD_E/2)];
        b->d+=dq.d; b->q+=dq.q;
        b->energy+=dq.d*dq.d+dq.q*dq.q;
        ++b->n;
        if(b->n==PERIOD_E/2*GD_FLUX_DIV &&
           !(b->d>.3f*b->n && (reverse?b->q:-b->q)>.09f*b->d)) return false;
    }
    if(tick+1==FLUX_TICKS) {
        // The last signed phase increment cancels the first. Allow rounding by one raw code.
        if(r->phase>1 && r->phase<65535) return false;
        gd_flux_complete=0x57020000u|(GD_FLUX_PERCENT<<8)|GD_FLUX_DIV;
    }
    return true;
}
