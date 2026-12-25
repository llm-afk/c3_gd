// FLP6. Adapt rotating excitation using the static DC bins. Fast path collects,
// the supervisor solves after gate-off. No encoder or new OD command.
#include "axis.h"
#include "axis_trace.h"
#include "gd_console_ident.h"
#include <string.h>
#include <math.h>
#define GD_FLUX_PERCENT 100
#define GD_FLUX_DIV 1
#include "gd_vprobe.h"
#include "gd_flux_short.h"

static unsigned tick;
static float measured_rs, measured_drop;
static bool live;
static axis_offline_ident_result_t solved;
static unsigned error;

bool gd_ident_active(void) { return live; }
void gd_ident_close(void) { live=false; }

void gd_ident_begin(void)
{
    gd_flux_complete=0;
    tick=0;
    error=0;
    solved=(axis_offline_ident_result_t){0};
    measured_rs=measured_drop=flux_voltage=0;
    live=true;
}

// Called once after the static probe. Reuse this fit and the applied
// voltage in the flux estimator. 0x2230 is a design target, not a clamp.
static unsigned fit_excitation(void)
{
    float dc[4];
    for(unsigned k=0;k<4;k++) {
        if(gd_vbins[k].count!=300) return AXIS_IDENT_BAD_FEEDBACK;
        dc[k]=gd_vbins[k].d/300;
    }
    float hi=(dc[0]+dc[3])*.5f,lo=(dc[1]+dc[2])*.5f,delta=hi-lo;
    if(!(delta>.35f && lo>0 && fmaxf(fabsf(dc[0]-dc[3]),fabsf(dc[1]-dc[2]))<fminf(.3f,.15f*delta)))
        return AXIS_IDENT_RESISTANCE;
    float rs=.35f/delta,drop=.85f-rs*hi;
    if(!(rs>.01f && rs<1 && drop>=0 && drop<.5f)) return AXIS_IDENT_RESISTANCE;
    float target=axis_offline_ident_cfg.current_limit_a;
    if(!(target>0 && isfinite(target))) return AXIS_IDENT_RESISTANCE;
    measured_rs=rs;
    measured_drop=drop;
    flux_voltage=fminf(1.05f,drop+rs*target);
    return 0;
}

int gd_ident_next(void)
{
    if (!live) return -AXIS_IDENT_BAD_FEEDBACK;
    if (tick==FIXED) {
        unsigned fit=fit_excitation();
        if(fit) return -(int)fit;
    }
    if (tick==FLUX_TICKS) return 0;
    // Bound ISR work even when the persisted 128-point table is validated on start.
    // No DC bin is used before tick 5300, flux bins start after FIXED.
    if(tick<84)gd_vbins[tick]=(vbin_t){0};
    else if(tick<88)gd_flux_bins[tick-84]=(flux_bin_t){0};
    record_t r={0};
    if (!flux_step(tick,axis_current_fb.vbus_v,axis_current_fb.current,&r) || !r.request_pwm)
        return -AXIS_IDENT_NO_SPEED;
    axis_current_output=r.duty;
    axis_current_measured_a=axis_abc_to_dq(axis_current_fb.current,axis_sincos(r.phase));
    unsigned stage=tick<5000?0:tick<7600?1:tick<FIXED?2:
        tick<FIXED+FORWARD?3:tick<FIXED+TURN?4:tick<FIXED+REVERSE?5:6;
    ++tick;
    if (tick%IDENT_DECIMATION==0) {
        unsigned n=tick/IDENT_DECIMATION;
        int d=(int)(axis_current_measured_a.d*100), q=(int)(axis_current_measured_a.q*100);
        atomic_store(&ident_points[n-1],(uint16_t)d|((unsigned)(uint16_t)q<<16));
        trace_publish(&ident_trace,n,stage,0);
    }
    return 1;
}
_Static_assert(FLUX_TICKS==IDENT_DECIMATION*IDENT_SAMPLES,"trace length");

static unsigned solve(void)
{
    if(gd_flux_complete!=0x57026401u) return AXIS_IDENT_BAD_FEEDBACK;
    const float rs=measured_rs,drop=measured_drop;
    float l[4];
    for(unsigned k=0;k<4;k++) {
        float re=0,im=0;
        for(unsigned j=0;j<20;j++) {
            vbin_t b=gd_vbins[4+k*20+j];
            if(b.count!=35) return AXIS_IDENT_BAD_FEEDBACK;
            axis_sincos_t sc=axis_sincos(j*65536u/20);
            float v=((k&1)?b.q:b.d)/350;
            re+=v*sc.cos; im-=v*sc.sin;
        }
        float norm=re*re+im*im;
        if(!(norm>.0009f)) return AXIS_IDENT_BAD_FEEDBACK;
        // DFT at 500 Hz. Compensate two ticks, then invert the discrete integrator.
        float zr=(-.17633558f*re-.24270510f*im)/norm;
        float zi=(-.24270510f*re+.17633558f*im)/norm;
        l[k]=AXIS_FAST_DT*(.5f*zr+3.15687576f*zi);
        if(!(l[k]>0 && l[k]<.1f)) return (k&1)?AXIS_IDENT_LQ:AXIS_IDENT_LD;
    }
    float ld=.5f*(l[0]+l[2]), lq=.5f*(l[1]+l[3]);
    if(fabsf(l[0]-l[2])>=.2f*ld) return AXIS_IDENT_LD;
    if(fabsf(l[1]-l[3])>=.2f*lq) return AXIS_IDENT_LQ;
    const float w=5*AXIS_TWO_PI_F;
    float proj[4],mag[4],psi=0,avg=0;
    for(unsigned k=0;k<4;k++) {
        flux_bin_t b=gd_flux_bins[k];
        if(b.n!=1000) return AXIS_IDENT_BAD_FEEDBACK;
        float d=b.d/1000,q=(k<2?b.q:-b.q)/1000;
        float a=sqrtf(d*d+q*q),var=b.energy/1000-a*a,limit=.35f*a+.30f;
        if(!(a>.3f && a<10 && d>.3f && -q>.09f*d && var>=-.01f && var<limit*limit))
            return AXIS_IDENT_NO_SPEED;
        float x=flux_voltage*cosf(1.5f*w*AXIS_FAST_DT)-rs*d+w*lq*q;
        float y=-flux_voltage*sinf(1.5f*w*AXIS_FAST_DT)-rs*q-w*lq*d;
        proj[k]=(y*d-x*q)/(a*w)-(ld-lq)*a;
        x-=.95492966f*drop*d/a; y-=.95492966f*drop*q/a;
        float e=sqrtf(x*x+y*y);
        if(!(e>0)) return AXIS_IDENT_FLUX;
        mag[k]=e/w-(ld-lq)*(d*y-q*x)/e;
        psi+=.25f*proj[k]; avg+=.25f*mag[k];
    }
    float variance=0;
    for(unsigned k=0;k<4;k++) {
        if(!(proj[k]>.65f*avg)) return AXIS_IDENT_FLUX;
        variance+=(proj[k]-psi)*(proj[k]-psi)*.25f;
        if(!(k&1) && (fabsf(.5f*(mag[k]+mag[k+1])-avg)>=.15f*avg ||
                      fabsf(mag[k]-mag[k+1])>=.24f*avg)) return AXIS_IDENT_FLUX;
    }
    if(!(avg>.0008f && fabsf(psi-avg)<.10f*avg && sqrtf(variance)<.08f*psi &&
         fabsf(proj[0]+proj[1]-proj[2]-proj[3])<.16f*psi)) return AXIS_IDENT_FLUX;
    solved=(axis_offline_ident_result_t){rs,ld,lq,psi};
    return AXIS_IDENT_OK;
}

void gd_ident_solve(void) { error=solve(); }
unsigned gd_ident_commit(axis_offline_ident_result_t *out)
{
    if(!error && !axis_offline_ident_result_valid(&solved)) error=AXIS_IDENT_BAD_FEEDBACK;
    if(!error) {
        *out=solved;
        atomic_store(&ident_trace.result[0],solved.resistance_ohm);
        atomic_store(&ident_trace.result[1],solved.ld_h);
        atomic_store(&ident_trace.result[2],solved.lq_h);
        atomic_store(&ident_trace.result[3],solved.flux_wb);
    }
    trace_publish(&ident_trace,IDENT_SAMPLES,6,error);
    return error;
}
