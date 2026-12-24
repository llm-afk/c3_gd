// Sensorless FLP5. Rotation times below are 10 kHz ticks before time scaling.
#pragma once
enum {
    STATIC_END=13000, WINDOW_CYCLES=4, ALIGN_END=3000, ACCEL=5000,
    SETTLE=1500, CHANGE=1000, DECEL=4000,
    RAMP_END=ALIGN_END+ACCEL, FIRST=RAMP_END+SETTLE,
    FIRST_END=FIRST+2000*WINDOW_CYCLES, SECOND=FIRST_END+ACCEL+SETTLE,
    SECOND_END=SECOND+1000*WINDOW_CYCLES, THIRD=SECOND_END+CHANGE+SETTLE,
    THIRD_END=THIRD+1000*WINDOW_CYCLES, LAST=THIRD_END+CHANGE+SETTLE,
    LAST_END=LAST+1000*WINDOW_CYCLES,
    FLUX_TICKS=STATIC_END+(LAST_END+DECEL)*GD_FLUX_DIV
};
_Static_assert(GD_FLUX_PERCENT>=40 && GD_FLUX_PERCENT<=100,"probe amplitude");
_Static_assert(GD_FLUX_DIV>=1 && GD_FLUX_DIV<=4,"probe time scale");
typedef struct {
    float d,q;             // sums in commanded frame
    float energy;          // sum of squared current magnitudes
    uint32_t n;
} flux_bin_t;
_Static_assert(sizeof(flux_bin_t)==16,"flux file ABI");
volatile flux_bin_t gd_flux_bins[4*WINDOW_CYCLES];
volatile uint32_t gd_flux_complete;

static bool flux_step(unsigned tick,float bus,axis_phase_current_t i,record_t *r)
{
    static uint32_t phi;
    static float sum_d,sum_q;

    // Let the rotor settle before either DC window.
    if(tick<STATIC_END) return probe_step(tick<2000 ? tick : tick<5000 ? 1999 : tick-3000,bus,i,r);
    if(tick>=FLUX_TICKS) return false;
    unsigned k=(tick-STATIC_END)/GD_FLUX_DIV;
    unsigned sub=(tick-STATIC_END)%GD_FLUX_DIV;
    if (!isfinite(bus) || bus<20 || bus>40 ||
        !isfinite(i.ia+i.ib+i.ic)) return false;
    float u=1.05f,hz=0;
    int stage=-1;
    unsigned t=0;
    if(k<ALIGN_END) u*=smooth_v(k/1999.f);
    else if(k<RAMP_END) hz=5*smooth_v((float)(k-ALIGN_END)/(ACCEL-1));
    else if(k<FIRST_END) {
        hz=5;
        if(k>=FIRST) {stage=0;t=k-FIRST;}
    } else if(k<SECOND_END) {
        float ramp=smooth_v((float)(k-FIRST_END)/(ACCEL-1));
        hz=5+5*ramp;
        u-=.05f*ramp;
        if(k>=SECOND) {stage=1;t=k-SECOND;}
    } else if(k<THIRD_END) {
        hz=10;
        u=1.f-.05f*smooth_v((float)(k-SECOND_END)/(CHANGE-1));
        if(k>=THIRD) {stage=2;t=k-THIRD;}
    } else if(k<LAST_END) {
        hz=10;
        u=.95f+.10f*smooth_v((float)(k-THIRD_END)/(CHANGE-1));
        if(k>=LAST) {stage=3;t=k-LAST;}
    } else {
        float ramp=1-smooth_v((float)(k-LAST_END)/(DECEL-1));
        hz=10*ramp;
        u=1.05f*ramp;
    }
    hz/=GD_FLUX_DIV;
    u*=GD_FLUX_PERCENT*.01f;
    phi+=(uint32_t)(hz*(4294967296.f/AXIS_FAST_HZ)+.5f);
    r->phase=phi>>16;
    axis_sincos_t sc=axis_sincos(r->phase);
    r->duty=axis_svpwm((axis_dq_t){u/bus,0},sc);
    r->request_pwm=true;
    r->amplitude=u;
    axis_dq_t dq=axis_abc_to_dq(i,sc);
    // Back EMF makes current lag the imposed voltage. Screen the final
    // 100 ms of acceleration and each steady cycle. Not a speed measurement.
    if(k>=RAMP_END-1000 && k<RAMP_END) {
        sum_d+=dq.d;
        sum_q+=dq.q;
        if(k==RAMP_END-1 && sub+1==GD_FLUX_DIV &&
           !(sum_d>300.f*GD_FLUX_DIV && -sum_q>.09f*sum_d)) return false;
    }
    if(stage>=0) {
        unsigned period=(stage ? 1000 : 2000)*GD_FLUX_DIV;
        t=t*GD_FLUX_DIV+sub;
        volatile flux_bin_t *b=&gd_flux_bins[WINDOW_CYCLES*stage+t/period];
        b->d+=dq.d; b->q+=dq.q;
        b->energy+=dq.d*dq.d+dq.q*dq.q;
        ++b->n;
        if(b->n==period && !(b->d>.3f*period && -b->q>.09f*b->d)) return false;
    }
    if(tick+1==FLUX_TICKS) gd_flux_complete=0x54000000u|(WINDOW_CYCLES<<16)|(GD_FLUX_PERCENT<<8)|GD_FLUX_DIV;
    return true;
}
