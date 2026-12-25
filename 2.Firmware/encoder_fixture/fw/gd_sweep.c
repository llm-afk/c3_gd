#include "fixture_lane.h"
#include "gd_sweep.h"
#include "kth.h"
#include "gd_ntc.h"
#include "gd_wave.h"
#include "sys_control.h"
#include "sys_update.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdatomic.h>

#ifdef GD_ID_DRAG
#include "gd_drag.h"
#include "qual.h"
static unsigned bad_ticks;
bool gd_drag_sample;
#ifdef GD_ENC_HOLD
// Dedicated fixed-angle interference test. All current settings below are mA.
#ifdef GD_ENC_60
enum { ENC_ID_MA=60000, ENC_TRIP_MA=70000, ENC_HOLD_MS=100,
       ARM_KEY=0x454e4132, START_KEY=0x454e4632 };
#else
enum { ENC_ID_MA=50000, ENC_TRIP_MA=70000, ENC_HOLD_MS=100,
       ARM_KEY=0x454e4131, START_KEY=0x454e4631 };
#endif
_Static_assert(ENC_ID_MA<ENC_TRIP_MA && AXIS_FAST_HZ==10000u,"encoder hold profile");
#elif defined(GD_DUAL_BENCH)
enum { ARM_KEY=0x44554131, START_KEY=0x44554631 };
#elif defined(GD_SCOPE_A)
enum { ARM_KEY=0x53434131, START_KEY=0x53434631 };
#else
enum { ARM_KEY=0x49444131, START_KEY=0x49444631 };
#endif
#else
#ifdef GD_VPROBE
#ifndef GD_FLUX_PERCENT
#define GD_FLUX_PERCENT 100
#endif
#ifndef GD_FLUX_DIV
#define GD_FLUX_DIV 1
#endif
#include "gd_vprobe.h"
#ifdef GD_FLUX_PROBE
#ifdef GD_FLUX_SHORT
#include "gd_flux_short.h"
enum { ARM_KEY=0x464c4136, START_KEY=0x464c5336 };
#else
#include "gd_flux_probe.h"
enum { ARM_KEY=0x464c4135, START_KEY=0x464c5335 };
#endif
#elif defined(GD_VPROBE)
enum { ARM_KEY=0x56494131, START_KEY=0x56495331 };
#endif
#else
enum { ARM_KEY=0x41524d31, START_KEY=0x46574431 };
#endif
#endif
// Only the SDO task edits settings. Locked from arm until exit.
// mV (ID_DRAG: Id mA), mHz, mA, sweep ms
#ifdef GD_ID_DRAG
#ifdef GD_ENC_HOLD
static unsigned settings[4]={0,0,ENC_TRIP_MA,ENC_HOLD_MS};
#else
static unsigned settings[4]={10000,100000,50000,221000};
#endif
#define TRACE_SCALE 100
#else
#ifdef GD_VPROBE
#ifdef GD_FLUX_PROBE
static unsigned settings[4]={1050*GD_FLUX_PERCENT/100,
#ifdef GD_FLUX_SHORT
    5000/GD_FLUX_DIV,
#else
    10000/GD_FLUX_DIV,
#endif
    10000,0};
#else
static unsigned settings[4]={1000,0,10000,1000};
#endif
#else
static unsigned settings[4];
#endif
#define TRACE_SCALE 1000
#endif
static profile_t profile;
static sweep_t wave;
static atomic_uint state, now, heartbeat, since;
#ifndef GD_ZERO
static unsigned total, stride;
#endif
#ifdef GD_EDGE10
#if !defined(GD_EDGE) || !defined(GD_ZERO)
#error Only for fixed duty edge recording
#endif
enum { ZERO_TRIP_MA=10000 };
#else
enum { ZERO_TRIP_MA=1500 };
#endif
static volatile unsigned trip_step, trip_raw_ma, trip_rebuilt_ma;
enum { IDLE, ARMED, QUEUED, ACTIVE, DONE, ABORTED, FAILED, EXPIRED };
enum { LEASE=AXIS_FAST_HZ/10 };
typedef struct {
#ifdef GD_ZERO
    uint16_t adc[3], reconstructed;
    float before[3], after[3];
#else
#ifdef GD_ID_DRAG
    uint32_t tick;
    int16_t id_ca,iq_ca,ud_mv,uq_mv;
#else
    uint32_t tick,a_ticks,b_ticks;
#endif
    uint16_t phase,a,b,c,valid,bus_cv;
    int16_t ia,ib,ic;
    uint16_t command;
#endif
} trace_t;
#ifndef GD_SCOPE_A
volatile trace_t gd_sweep_trace[20];
#endif
#ifdef GD_PLANE_TEST
volatile uint16_t gd_bc_trace[512][3];
#endif
_Static_assert(sizeof(trace_t)==32, "trace format");
static volatile unsigned rows, phase, peak_ma;
static volatile unsigned run_id;

static bool configured(void)
{
    return
#ifndef GD_ZERO
#ifdef GD_VPROBE
        settings[2]==10000 &&
#elif defined(GD_SCOPE_A)
#ifdef GD_SCOPE_200
        axis_current_cfg.id_bw_hz==200.f && axis_current_cfg.iq_bw_hz==200.f &&
#endif
#ifdef GD_ENC_HOLD
        settings[0]==ENC_ID_MA && settings[1]==0 &&
        settings[2]==ENC_TRIP_MA && settings[3]==ENC_HOLD_MS &&
#else
        (settings[0]==1 || settings[0]==5000 || settings[0]==40000) &&
        settings[1]==0 && settings[2]==(settings[0]==40000 ? 50000u : 10000u) &&
        settings[3]==(settings[0]==1 ? 0u : 100u) &&
#endif
#else
        settings[0] && settings[1] && settings[2] && settings[3] &&
#endif
#endif
#ifdef GD_ID_DRAG
        axis_current_cfg.id_bw_hz==200.f && axis_current_cfg.iq_bw_hz==200.f && settings[0]==10000 && settings[1]==100000 && settings[2]==50000 && settings[3]==221000u && selected==FIX_MASK && !cal[1][4] && !cal[0][4] &&
#endif
        settings[2] <= 1000.f*axis_current_cfg.current_limit_a &&
        settings[2] < 1000.f*axis_cfg.hw_overcurrent_a;
}
bool gd_sweep_read(unsigned index, uint32_t *out)
{
#ifndef GD_SCOPE_A
    if (index>=0x2700 && index<0x2b00) {
        unsigned slot=index-0x2700;
        unsigned s=atomic_load(&state);
        if (s<DONE || slot/8>=rows || axis_ops.read_pwm_state()) return false;
        trace_t copy=gd_sweep_trace[slot/8];
        __builtin_memcpy(out,(const unsigned char*)&copy+(slot%8)*4,4);
        return true;
    }
#endif
#ifdef GD_FLUX_PROBE
    if(index==0x2623) { *out=FLUX_TICKS/10; return true; }
#endif
    if (index>=0x2620 && index<=0x2623) *out=settings[index-0x2620];
    else switch(index) {
    case 0x2624: *out=atomic_load(&state); break;
    case 0x2625: *out=rows; break;
    case 0x2626: *out=phase; break;
    case 0x2627: *out=peak_ma; break;
    case 0x262d: *out=trip_step; break;
    case 0x262e: *out=trip_raw_ma; break;
    case 0x262f: *out=trip_rebuilt_ma; break;
    case 0x2629: *out=run_id; break;
#ifdef GD_ENC_HOLD
    case 0x262a: *out=ENC_ID_MA==60000 ? 0x454e5032 : 0x454e5031; break;
#elif defined(GD_DUAL_BENCH)
    case 0x262a: *out=0x44555031; break;
#elif defined(GD_SCOPE_A)
    case 0x262a: *out=0x53435031; break;
#elif defined(GD_VPROBE)
#ifdef GD_FLUX_PROBE
#ifdef GD_FLUX_SHORT
    case 0x262a: *out=0x464c5036; break;
#else
    case 0x262a: *out=0x464c5035; break;
#endif
#else
    case 0x262a: *out=0x56495031; break;
#endif
#elif defined(GD_ID_DRAG)
#ifdef GD_DRAG_ABC
    case 0x262a: *out=0x41423138; break;
#else
    case 0x262a: *out=0x49444433; break;
#endif
#elif defined(GD_FULL_A)
    case 0x262a: *out=0x46414c32; break;
#elif defined(GD_PHASE_A)
    case 0x262a: *out=0x50484131; break;
#elif defined(GD_EDGE10)
    case 0x262a: *out=0x45443130; break;
#elif defined(GD_ZERO)
    case 0x262a: *out=0x5a45524f; break;
#else
    case 0x262a: *out=0x47440100u | (GD_KTH_ENABLE_A ? 7u : 6u); break;
#endif
    case 0x262c: *out=AXIS_FAST_HZ; break;
    case 0x262b: *out=axis_ops.read_pwm_state() ? 1u : 0u; break;
    case 0x2628: *out=GD_MOTOR_R25; break;
    default: return false;
    }
    return true;
}
bool gd_sweep_write(unsigned index, uint32_t value)
{
#ifdef GD_VPROBE
    if (index!=0x2624) return false;
#endif
#ifndef GD_ZERO
#ifdef GD_SHORT_BC
#ifdef GD_ID_DRAG
#ifdef GD_ENC_HOLD
    static const unsigned max[]={ENC_ID_MA,0,0,0};
#else
    static const unsigned max[]={10000,100000,50000,221000};
#endif
#elif defined(GD_PLANE_TEST)
    static const unsigned max[]={700,1000,10000,20000};
#elif defined(GD_OBSERVE20)
    static const unsigned max[]={500,1000,10000,20000};
#elif defined(GD_RAMP300)
    static const unsigned max[]={300,500,10000,10000};
#elif defined(GD_SLOW_RAMP)
    static const unsigned max[]={150,500,10000,10000};
#elif defined(GD_A2_RUN)
    static const unsigned max[]={100,1000,10000,10000};
#else
    static const unsigned max[]={100,1000,10000,200};
#endif
    if (run_id || (index==0x2624 && value==0x52455631)) {
        if (index!=0x2624 || (value!=0 && value!=0x50494e47)) return false;
    }
#else
    static const unsigned max[]={3000,10000,20000,5000};
#endif
#endif
    unsigned s=atomic_load(&state);
    if (index==0x2624 && !value) {
        if (s==ARMED || s==QUEUED || s==ACTIVE) atomic_store(&state,ABORTED);
        return sys_request(SYS_DISABLE);
    }
    if (index==0x2624 && value==0x50494e47) {
        unsigned t=atomic_load(&now);
        if ((s!=ACTIVE && s!=QUEUED) || t-atomic_load(&heartbeat)>=LEASE) return false;
        atomic_store(&heartbeat,t);
        return true;
    }
    if (s==ACTIVE || s==QUEUED || !sys_idle_confirmed() || sys_update_state()!=UPDATE_IDLE)
        return false;
#ifdef GD_ZERO
    if (run_id || index!=0x2624) return false;
    settings[2]=ZERO_TRIP_MA;
#else
    if (index>=0x2620 && index<=0x2623) {
        if (s==ARMED || !value || value>max[index-0x2620]) return false;
#ifdef GD_ENC_HOLD
        if (index!=0x2620 || value!=ENC_ID_MA) return false;
#elif defined(GD_SCOPE_A)
        // 1 = neutral, otherwise fixed positive Id in mA. No speed or duration command.
        if (index!=0x2620 || (value!=1 && value!=5000 && value!=40000)) return false;
        settings[2]=value==40000 ? 50000 : 10000;
        settings[3]=value==1 ? 0 : 100;
#endif
        settings[index-0x2620]=value;
        return true;
    }
#endif
    if (index!=0x2624 || !configured()) return false;
    if (value==ARM_KEY && s!=ARMED) {
        atomic_store(&since,atomic_load(&now));
        atomic_store(&state,ARMED);
        return true;
    }
#ifdef GD_ZERO
    if (s!=ARMED || value!=0x5a45524f || run_id) return false;
#else
    if (s!=ARMED || (value!=START_KEY || run_id)) return false;
#endif
    if (atomic_load(&now)-atomic_load(&since)>=2*AXIS_FAST_HZ) return false;
#ifdef GD_ZERO
    profile=(profile_t){.trip=ZERO_TRIP_MA/1000.f};
#else
    profile=(profile_t){settings[0]/1000.f,settings[1]*(value==START_KEY?.001f:-.001f),
        settings[2]/1000.f,AXIS_FAST_HZ/5,AXIS_FAST_HZ/10,settings[3]*(AXIS_FAST_HZ/1000)};
#ifdef GD_A2_RUN
    // The requested interval is the constant-speed segment.
    profile.sweep+=100000;
#endif
    total=2*profile.ramp+profile.hold+profile.sweep;
#ifdef GD_VPROBE
#ifdef GD_FLUX_PROBE
    total=FLUX_TICKS;
#else
    total=10000;
#endif
#endif
#ifdef GD_SCOPE_A
    total=settings[0]==1 ? 94 : 2*profile.ramp+profile.hold;
#endif
#ifdef GD_A2_RUN
    stride=(total-1)/19;
#else
    stride=(total-64+63)/64;
#endif // Reserve 64 full-rate startup samples.
    #endif
    atomic_store(&heartbeat,atomic_load(&now));
    unsigned expected=ARMED;
    if (!atomic_compare_exchange_strong(&state,&expected,QUEUED)) return false;
    if (sys_request(SYS_SWEEP)) return true;
    atomic_store(&state,FAILED);
    return false;
}
void gd_sweep_clock(unsigned t)
{
#ifdef GD_ID_DRAG
    gd_drag_sample=false;
#endif
    atomic_store_explicit(&now,t,memory_order_relaxed);
    unsigned s=atomic_load(&state);
    if ((s==ARMED && t-atomic_load(&since)>=2*AXIS_FAST_HZ) ||
        ((s==QUEUED || s==ACTIVE) && t-atomic_load(&heartbeat)>=LEASE))
        atomic_store(&state,EXPIRED);
}
bool gd_sweep_queued(void) { return atomic_load(&state)==QUEUED; }
bool gd_sweep_cancelled(void) { return atomic_load(&state)==ABORTED; }
bool gd_sweep_active(void) { return atomic_load(&state)==ACTIVE; }
bool gd_sweep_begin(void)
{
    if (!gd_sweep_queued()) return false;
    wave=(sweep_t){0};
#ifdef GD_ID_DRAG
    bad_ticks=0;
#endif
    ++run_id;
    rows=phase=peak_ma=0;
    trip_step=trip_raw_ma=trip_rebuilt_ma=0;
    atomic_store(&state,ACTIVE);
    return true;
}
void gd_sweep_end(bool failed)
{
    unsigned s=atomic_load(&state);
    if (s==ACTIVE || s==QUEUED || (failed && s==DONE))
        atomic_store(&state,failed?FAILED:ABORTED);
}
bool gd_sweep_over(float amps, float raw, float rebuilt)
{
    if (amps>peak_ma*.001f && amps<1000.f) peak_ma=(unsigned)(amps*1000);
    bool over=!isfinite(amps) || amps>=profile.trip;
    if (over && !trip_step && gd_sweep_active()) {
        trip_raw_ma=raw>=0 && raw<1000 ? (unsigned)(raw*1000) : UINT32_MAX;
        trip_rebuilt_ma=rebuilt>=0 && rebuilt<1000 ? (unsigned)(rebuilt*1000) : UINT32_MAX;
        trip_step=wave.tick+1; // one-based, 0 means no trip
    }
    return over;
}
#ifdef GD_ZERO
void gd_zero_sample(unsigned phase,float a,float b,float c)
{
    if (!gd_sweep_active() || rows>=20) return;
    axis_phase_current_t i=axis_current_fb.current;
    trace_t row={.reconstructed=phase,.before={a,b,c},.after={i.ia,i.ib,i.ic}};
    gd_zero_adc(row.adc);
    gd_sweep_trace[rows]=row;
    rows++;
}
bool gd_sweep_next(void)
{
    _Static_assert(AXIS_FAST_HZ==10000, "zero timing");
    if (!gd_sweep_active()) return false;
    if (++wave.tick>=96) { atomic_store(&state,DONE); return false; }
    axis_current_output=(axis_pwm_duty_t){.5f,.5f,.5f};
    return true;
}
#else
bool gd_sweep_next(void)
{
    record_t r={0};
    if (!gd_sweep_active()) return false;
    if(after_xy && total==2315000 && wave.tick>=after_xy+POST){
       total=wave.tick+52000;
       profile.sweep=total-2*profile.ramp-profile.hold;
    }
    if (wave.tick>=total) { atomic_store(&state,DONE); return false; }
#ifdef GD_VPROBE
#ifdef GD_FLUX_PROBE
    if (!flux_step(wave.tick++,axis_current_fb.vbus_v,axis_current_fb.current,&r)) {
#else
    if (!probe_step(wave.tick++,axis_current_fb.vbus_v,axis_current_fb.current,&r)) {
#endif
        atomic_store(&state,FAILED);
        return false;
    }
#elif defined(GD_SCOPE_A)
    unsigned k=wave.tick++;
    if (settings[0]==1) {
        axis_current_output=(axis_pwm_duty_t){.5f,.5f,.5f};
        return true;
    }
    float progress=(float)(k<total/2 ? k : total-1-k)/profile.ramp;
    r.amplitude=profile.id_a*drag_s(progress);
    r.request_pwm=true; // phase remains fixed at zero
#else
    step(&wave,&profile,true,true,axis_current_fb.vbus_v,0,&r);
#endif
    if (!r.request_pwm) { atomic_store(&state,FAILED); return false; }
#ifdef GD_ID_DRAG
    if (!drag_control(&r,&bad_ticks) || !qualify_xy(wave.tick-1,axis_encoder_fb.pair.fresh|(axis_encoder_fb.pair.secondary_fresh?4u:0u),axis_encoder_fb.pair.a,axis_encoder_fb.pair.b)) { atomic_store(&state,FAILED); return false; }
    gd_drag_sample=true;
#endif
    phase=r.phase;
#ifdef GD_PLANE_TEST
    // At 10 kHz capture once per 41 ms, including both ramps.
    if ((wave.tick-1)%410u==0 && (wave.tick-1)/410u<512u) {
        volatile uint16_t *bc=gd_bc_trace[(wave.tick-1)/410u];
        bc[0]=axis_encoder_fb.pair.b;
        bc[1]=axis_encoder_fb.sec_raw;
        bc[2]=axis_encoder_fb.pair.fresh|(axis_encoder_fb.pair.secondary_fresh?4:0);
    }
#endif
    axis_current_output=r.duty;
#ifndef GD_SCOPE_A
#ifdef GD_A2_RUN
    if (rows<20 && wave.tick-1==(rows==19 ? total-1 : rows*stride)) {
#else
    if (rows<20 && wave.tick-1==(rows<64 ? rows : 64+(rows-64)*stride)) {
#endif
#ifndef GD_VPROBE
        axis_pair_t p=axis_encoder_fb.pair;
#endif
        axis_phase_current_t i=axis_current_fb.current;
        gd_sweep_trace[rows]=(trace_t){wave.tick-1,
#ifdef GD_ID_DRAG
            (int16_t)(axis_current_measured_a.d*TRACE_SCALE),(int16_t)(axis_current_measured_a.q*TRACE_SCALE),
            (int16_t)(axis_current_voltage_v.d*1000),(int16_t)(axis_current_voltage_v.q*1000),
 #elif defined(GD_VPROBE)
            0,0,
#else
            p.a_ticks,p.b_ticks,
#endif
#ifdef GD_VPROBE
            r.phase,0,0,0,0,
#else
            r.phase,p.a,p.b,
            axis_encoder_fb.sec_raw,p.fresh|(p.secondary_fresh?4:0),
#endif
            (uint16_t)(axis_current_fb.vbus_v*100.f),
            (int16_t)(i.ia*TRACE_SCALE),(int16_t)(i.ib*TRACE_SCALE),(int16_t)(i.ic*TRACE_SCALE),
            (uint16_t)(r.amplitude*1000)};
        rows++;
    }
#endif
    return true;
}

#endif

#ifdef GD_SCOPE_A
bool gd_scope_holding(void)
{
    return settings[0]!=1 && wave.tick>profile.ramp && wave.tick<=profile.ramp+profile.hold;
}
#endif

