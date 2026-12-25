#include "axis.h"
#ifdef GD_SWEEP
#include "gd_sweep.h"
#endif
#ifdef GD_CONSOLE
#include "gd_console_ident.h"
#include "axis_joint.h"
extern void gd_rotor_reset(void);
static volatile bool gd_permit;
bool gd_axis_permit(void){return gd_permit;}
#endif
#include "axis_sampling.h"
#include "axis_trace.h"
#ifdef C3_RTT_OBS
#include "axis_rtt_obs.h"
#endif
#include <math.h>
#include <stdatomic.h>

#define OFFSET_WAIT_TICKS (AXIS_FAST_HZ / 10u)
#define OFFSET_SAMPLES (AXIS_FAST_HZ / 10u)
#define ENCODER_SETTLE_TICKS (AXIS_FAST_HZ / 50u)
#include "axis_offset_check.h"
#ifndef GD_CONSOLE
#define PHASE_TRIP_A 120.0f
#endif

static axis_rebuild_t sample_phase;
#ifdef GD_DYNAMIC_PAIR
#include "gd_offset.h"
static bool three_phase_window;
#endif

#define SLOW_TIMEOUT_TICKS (AXIS_FAST_HZ / 100u)

axis_fb_t axis_fb;

// 单核单写者。一次性结果确认与指令一起发布，不能跨动作、跨槽复用。
typedef struct {
    axis_cmd_t cmd;
    bool accept_result;
} input_t;
static input_t inputs[2];
static _Atomic unsigned thermal_trip;
static _Atomic unsigned published;

// 快环跨拍持有的状态。瞬时测量直接写快照，慢环派生量只存在于 axis_fb。
typedef struct {
    uint32_t sequence, fast_tick, task_sequence;
#ifdef C3_THERMAL_MODEL_HEADER
    uint64_t i2_sum_q14;
#endif
    axis_state_t state;
    axis_fault_t fault;
    axis_task_t task;
    axis_task_status_t task_status;
    axis_phase_current_t current_offset;
    float kt_nm_a, peak_current_a;
    uint32_t fault_latched, fault_active;
    uint8_t task_error;
    axis_task_result_t result;
} fast_state_t;
static fast_state_t fb;

// 反向单槽。中断可用故障变化覆盖未读的整拍，主任务占用时不写。
enum { FREE, READY, READING };
static struct {
    _Atomic unsigned owner;
    fast_state_t state;
    axis_resistance_fb_t observer;
    axis_phase_current_t current;
#ifdef GD_CONSOLE
    float iq_sum;
    unsigned iq_count;
#endif
    float position_rad, speed_rad_s, vbus_v;
    axis_encoder_fb_t encoder;
    uint16_t angle;
    bool pwm_enabled;
} snapshot;
static enum { BRIDGE_OFF, PRELOAD, ON } bridge;
static bool armed;
static bool config_ok;
static uint32_t ticks_left;
static unsigned init_tick;
static axis_phase_current_t offset_mean, offset_m2;
volatile axis_offset_stats_t axis_offset_stats;
static axis_dq_t applied_v;
#ifndef GD_CONSOLE
static uint16_t ident_angle;
#endif
static bool position_ready;
static bool tracking;

static void stop(axis_fault_t fault, axis_task_status_t result)
{
    axis_ops.set_pwm_state(false);
#ifdef GD_CONSOLE
    gd_permit=false;
    gd_ident_close();
#endif
    if (axis_ops.read_pwm_state()) {
        fb.fault_latched |= AXIS_FAULT_BIT(AXIS_FAULT_PWM_STATE);
        if (!fault) fault = AXIS_FAULT_PWM_STATE;
    }
    if (fault) fb.fault_latched |= AXIS_FAULT_BIT(fault);
#ifdef GD_SWEEP
    if (fb.state==AXIS_SWEEP) gd_sweep_end(fault!=AXIS_FAULT_NONE);
#endif
    bridge = BRIDGE_OFF;
    axis_current_cmd = (axis_current_cmd_t){0};
    if (config_ok) axis_current_loop_init();
    if (axis_task_active(fb.task_status)) {
        fb.task_status = fault ? AXIS_TASK_FAILED : result;
        axis_encoder_calib_cmd.run = false;
        axis_offline_ident_cmd.run = false;
        if (fb.task == AXIS_TASK_ENCODER_CALIB &&
            axis_encoder_calib_output.state == AXIS_ENCODER_CALIB_RUNNING) axis_encoder_calib_init();
        if (fb.task == AXIS_TASK_OFFLINE_IDENT &&
            axis_offline_ident_output.state == AXIS_OFFLINE_IDENT_RUNNING) axis_offline_ident_init();
    }
    fb.state = AXIS_IDLE;
    fb.fault = fault;
    armed = false;
}

static float peak(axis_phase_current_t x)
{
    if (!isfinite(x.ia) || !isfinite(x.ib) || !isfinite(x.ic)) return INFINITY;
    float ab = fabsf(x.ia) > fabsf(x.ib) ? fabsf(x.ia) : fabsf(x.ib);
    return ab > fabsf(x.ic) ? ab : fabsf(x.ic);
}

static _Atomic unsigned refresh_pending;
void axis_refresh(unsigned mask)
{
    atomic_fetch_or_explicit(&refresh_pending, mask, memory_order_release);
}

// The ISR requests a reset. Only the slow task owns the observer state.
static atomic_bool reset_observer;

static void init_observer(void)
{
    axis_resistance_init(&(axis_resistance_motor_t){
        .period_s = AXIS_SLOW_DT,
        .nominal_ohm = axis_current_cfg.resistance_ohm,
        .ld_h = axis_current_cfg.ld_h,
        .lq_h = axis_current_cfg.lq_h,
        .flux_wb = axis_current_cfg.flux_wb,
        .pole_pairs = axis_encoder_cfg.pole_pairs,
    });
}

#ifdef GD_CONSOLE
_Static_assert(AXIS_FAST_HZ==10000, "recalculate the 100 Hz pole");
volatile float gd_bus_raw, gd_trip_raw, gd_trip_filtered;
volatile unsigned gd_trip_tick;
static float filtered_bus(float v)
{
    static bool ready;
    static float y;
    static float prev1, prev2;
    gd_bus_raw=v;
    if(!isfinite(v)){ready=false;prev1=prev2=v;return v;}
    float median=v;
    if(!ready){prev1=prev2=v;}
    else {
        float a=prev2,b=prev1,c=v;
        if(a>b){float t=a;a=b;b=t;}
        if(b>c){float t=b;b=c;c=t;}
        if(a>b){float t=a;a=b;b=t;}
        median=b;
        prev2=prev1;
        prev1=v;
    }
    if(!ready || fabsf(median-y)<.0001f)y=median;
    else {static axis_pole_t bus_pole; y+=axis_pole(&bus_pole,axis_current_cfg.vfc,AXIS_FAST_HZ)*(median-y);}
    ready=true;
    return y;
}
#endif
static axis_fault_t bus_fault(float v)
{
    if (!isfinite(v)) return AXIS_FAULT_ADC_INIT;
#ifdef GD_CONSOLE
    if((v<=axis_protection_cfg.vbus_low_v || v>=axis_protection_cfg.vbus_high_v) &&
       !(fb.fault_latched & (AXIS_FAULT_BIT(AXIS_FAULT_UNDERVOLTAGE) |
                             AXIS_FAULT_BIT(AXIS_FAULT_OVERVOLTAGE)))){
        gd_trip_raw=gd_bus_raw;
        gd_trip_filtered=v;
        gd_trip_tick=fb.fast_tick;
    }
#endif
    if (v <= axis_protection_cfg.vbus_low_v) return AXIS_FAULT_UNDERVOLTAGE;
    if (v >= axis_protection_cfg.vbus_high_v) return AXIS_FAULT_OVERVOLTAGE;
    return AXIS_FAULT_NONE;
}

static axis_fault_t check_environment(void)
{
    const axis_fault_t fault = bus_fault(axis_current_fb.vbus_v);
    if (fault) return fault;
    unsigned mask = atomic_load_explicit(&thermal_trip, memory_order_acquire);
    return mask ? (axis_fault_t)__builtin_ctz(mask) : AXIS_FAULT_NONE;
}

// Welford statistics, updated only during the bridge-off self-check.
static inline void offset_sample(float value, float weight, float *mean, float *m2)
{
    const float delta = value - *mean;
    *mean += delta * weight;
    *m2 += delta * (value - *mean);
}

static float offset_std(float m2)
{
    return m2 > 0 ? sqrtf(m2 / OFFSET_SAMPLES) : 0;
}

static void initialize(axis_phase_current_t raw, bool fresh)
{
    if (!init_tick) {
        if (!fresh) return;
        axis_offset_stats = (axis_offset_stats_t){0};
        axis_ops.set_pwm_state(false);
        if (axis_ops.read_pwm_state()) {
            stop(AXIS_FAULT_PWM_STATE, AXIS_TASK_FAILED);
            return;
        }
        config_ok = axis_config_valid();
        if (!config_ok) {
            stop(AXIS_FAULT_CONFIG, AXIS_TASK_FAILED);
            return;
        }
        atomic_store(&reset_observer, true);
        if (!position_ready) tracking = false;
        offset_mean = offset_m2 = (axis_phase_current_t){0};
        init_tick = 1;
        return;
    }
    if (axis_ops.read_pwm_state()) {
        stop(AXIS_FAULT_PWM_STATE, AXIS_TASK_FAILED);
        return;
    }
    const unsigned tick = init_tick++;
#if !defined(GD_VPROBE) && !defined(GD_CONSOLE)
    if (!tracking && tick >= ENCODER_SETTLE_TICKS &&
        axis_encoder_fb.pri_valid && axis_encoder_fb.sec_valid) {
        axis_encoder_init();
        tracking = true;
    }
#endif
#ifdef GD_DYNAMIC_PAIR
    if (tick == OFFSET_WAIT_TICKS) gd_offset_select(true);
#endif
    if (tick <= OFFSET_WAIT_TICKS) return;
    unsigned n = tick - OFFSET_WAIT_TICKS;
#ifdef GD_DYNAMIC_PAIR
    static axis_phase_current_t group;
    const bool spare=(n & 1u)!=0;
    axis_phase_current_t last;
    if (!gd_pair_read(&last,(axis_rebuild_t)(spare ? GD_PRIMARY : GD_SPARE)) ||
        !offset_peak_ok(peak(raw)) || !offset_peak_ok(peak(last))) {
        gd_offset_select(false);
        stop(AXIS_FAULT_CURRENT_OFFSET, AXIS_TASK_FAILED);
        return;
    }
    gd_offset_merge(&group,spare,raw,last);
    if (spare) {
        gd_offset_select(false);
        return;
    }
    n/=2u;
    if (n<OFFSET_SAMPLES) gd_offset_select(true);
    raw=group;
#else
    if (!offset_peak_ok(peak(raw))) {
        stop(AXIS_FAULT_CURRENT_OFFSET, AXIS_TASK_FAILED);
        return;
    }
#endif
    const float weight = 1.0f / (float)n;
    offset_sample(raw.ia, weight, &offset_mean.ia, &offset_m2.ia);
    offset_sample(raw.ib, weight, &offset_mean.ib, &offset_m2.ib);
    offset_sample(raw.ic, weight, &offset_mean.ic, &offset_m2.ic);
    if (n < OFFSET_SAMPLES) return;
    axis_offset_stats.mean_a = offset_mean;
    axis_offset_stats.std_a = (axis_phase_current_t){
        offset_std(offset_m2.ia), offset_std(offset_m2.ib), offset_std(offset_m2.ic),
    };
    axis_offset_stats.samples = n;
    if (!offset_window_ok(peak(offset_mean), peak(axis_offset_stats.std_a))) {
        stop(AXIS_FAULT_CURRENT_OFFSET, AXIS_TASK_FAILED);
        return;
    }
#if !defined(GD_SWEEP) && !defined(GD_CONSOLE)
    if (!tracking || !axis_encoder_fb.pri_valid || !axis_encoder_fb.sec_valid ||
        (!position_ready && !axis_encoder_position_consistent())) {
        stop(AXIS_FAULT_ENCODER, AXIS_TASK_FAILED);
        return;
    }
#endif
    axis_fault_t fault = axis_ops.read_pwm_trip();
    if (!fault && axis_ops.read_pwm_state()) fault = AXIS_FAULT_PWM_STATE;
    if (!fault) fault = check_environment();
    if (fault) {
        stop(fault, AXIS_TASK_FAILED);
        return;
    }
    // 故障后重新自检不丢失此前累计的整圈位置。
#if !defined(GD_SWEEP) && !defined(GD_CONSOLE)
    position_ready = true;
#endif
    fb.current_offset = offset_mean;
    fb.kt_nm_a = axis_torque_from_iq(1.0f);
    axis_current_loop_init();
    fb.state = AXIS_IDLE;
}

static axis_fault_t check_inputs(const axis_cmd_t *cmd)
{
    if (fb.state == AXIS_MIT && !axis_mit_valid(&cmd->mit)) return AXIS_FAULT_COMMAND;
#ifdef GD_CONSOLE
    const bool zero = cmd->zero && cmd->state==AXIS_IDLE && fb.state==AXIS_IDLE && bridge!=ON;
    if(cmd->state==AXIS_ENCODER_CALIB){
        if(axis_encoder_fb.pair.fresh!=3 || !axis_encoder_fb.sec_valid)return AXIS_FAULT_ENCODER;
    }else if(cmd->state==AXIS_MIT){
        if(!axis_encoder_fb.pri_valid)return AXIS_FAULT_ENCODER;
    }else if (!zero && cmd->state!=AXIS_OFFLINE_IDENT) return AXIS_FAULT_COMMAND;
#elif defined(GD_SWEEP)
    if (fb.state!=AXIS_SWEEP || !gd_sweep_active()) return AXIS_FAULT_TIMEOUT;
#else
    if (!axis_encoder_fb.pri_valid || (((bridge != ON && fb.state != AXIS_ENCODER_CALIB) || axis_encoder_paired(&axis_encoder_cfg.table)) &&
        !axis_encoder_fb.sec_valid)) return AXIS_FAULT_ENCODER;
#endif
    const axis_fault_t fault = check_environment();
    if (fault) return fault;
    float measured = peak(axis_current_fb.current);
    if (!isfinite(measured)) return AXIS_FAULT_CURRENT;
#ifdef GD_SWEEP
    const float raw_peak=measured;
#ifdef GD_ZERO
    const axis_phase_current_t before=axis_current_fb.current;
#endif
    float rebuilt_peak=-1.f;
#endif
    if (bridge == ON) {
#ifdef GD_DYNAMIC_PAIR
        const axis_phase_current_t first = axis_current_fb.current;
#endif
        axis_reconstruct(&axis_current_fb.current, sample_phase);
        const float rebuilt = peak(axis_current_fb.current);
#ifdef GD_SWEEP
        rebuilt_peak=rebuilt;
#endif
        if (rebuilt > measured) measured = rebuilt;
#ifdef GD_DYNAMIC_PAIR
        axis_phase_current_t other;
        if (gd_pair_read(&other,sample_phase)) {
            other.ia-=fb.current_offset.ia;
            other.ib-=fb.current_offset.ib;
            other.ic-=fb.current_offset.ic;
            const axis_phase_current_t last = other;
            axis_reconstruct(&other,sample_phase);
            const float second=peak(other);
            if (!isfinite(second)) return AXIS_FAULT_CURRENT;
            if (second>measured) measured=second;
#ifdef GD_SWEEP
            if (second>rebuilt_peak) rebuilt_peak=second;
#endif
            // Keep both reconstructed peaks for protection even when using all phases.
            axis_phase_current_t *i=&axis_current_fb.current;
            if (three_phase_window) {
                *i = gd_three_phase_current(first, last);
                const float centered_peak = peak(*i);
                if (!isfinite(centered_peak)) return AXIS_FAULT_CURRENT;
                if (centered_peak > measured) measured = centered_peak;
            } else {
                i->ia=.5f*(i->ia+other.ia);
                i->ib=.5f*(i->ib+other.ib);
                i->ic=.5f*(i->ic+other.ic);
            }
        }
#endif
    }
    if (measured > fb.peak_current_a) fb.peak_current_a = measured;
    // Absolute phase peak after offset compensation, independent of the dq command limit.
#ifdef GD_SWEEP
#ifdef GD_ZERO
    gd_zero_sample(bridge==ON ? (unsigned)sample_phase : 255u,before.ia,before.ib,before.ic);
#endif
    if (gd_sweep_over(measured,raw_peak,rebuilt_peak)) return AXIS_FAULT_CURRENT;
#endif
#ifdef GD_CONSOLE
    if (gd_phase_overcurrent(measured)) return AXIS_FAULT_CURRENT;
#else
    if (measured >= PHASE_TRIP_A) return AXIS_FAULT_CURRENT;
#endif
    // Calibration retains its measured-current trip.
    if (fb.state == AXIS_ENCODER_CALIB && measured > axis_encoder_calib_cfg.align_current_a + 5.0f)
        return AXIS_FAULT_CURRENT;
#ifndef GD_CONSOLE
    if (fb.state == AXIS_OFFLINE_IDENT && measured > axis_offline_ident_cfg.current_limit_a + 5.0f)
        return AXIS_FAULT_CURRENT;
#endif
    return AXIS_FAULT_NONE;
}

static void start(axis_state_t state)
{
    armed = false;
    fb.state = state;
#ifdef GD_SWEEP
    if (state!=AXIS_SWEEP || !gd_sweep_begin()) {
        stop(AXIS_FAULT_COMMAND,AXIS_TASK_FAILED);
        return;
    }
#endif
    fb.peak_current_a = 0;
    ticks_left = UINT32_MAX;
    if (state == AXIS_ENCODER_CALIB) ticks_left = axis_encoder_calib_timeout_ms() * (AXIS_FAST_HZ / 1000u);
    if (state == AXIS_OFFLINE_IDENT) ticks_left = 22u * AXIS_FAST_HZ;
    if (state == AXIS_ENCODER_CALIB || state == AXIS_OFFLINE_IDENT) {
        fb.task_error = 0;
        fb.task_sequence = fb.sequence;
        fb.task_status = AXIS_TASK_RUNNING;
        if (state == AXIS_ENCODER_CALIB) {
            fb.task = AXIS_TASK_ENCODER_CALIB;
            trace_begin(&cal_trace);
            axis_encoder_calib_init();
            if (!axis_encoder_calib_valid(&axis_encoder_calib_cfg)) {
                fb.task_error = AXIS_CALIB_BAD_CONFIG;
                stop(AXIS_FAULT_NONE, AXIS_TASK_FAILED);
                return;
            }
            axis_encoder_calib_cmd.run = true;
        } else {
            fb.task = AXIS_TASK_OFFLINE_IDENT;
            trace_begin(&ident_trace);
#ifdef GD_CONSOLE
            gd_ident_begin();
#else
            ident_angle = axis_encoder_output.theta_e;
            axis_offline_ident_init();
            if (!axis_offline_ident_valid(&axis_offline_ident_cfg)) {
                fb.task_error = AXIS_IDENT_BAD_CONFIG;
                stop(AXIS_FAULT_NONE, AXIS_TASK_FAILED);
                return;
            }
            axis_offline_ident_cmd.run = true;
#endif
        }
    }
#ifdef GD_CONSOLE
    // sys_action_ready checked the entire live configuration under the task lock.
    // Keep startup self-test and fast-loop interlocks, avoid re-scanning the table here.
    if (!config_ok) {
#else
    if (!axis_config_valid()) {
#endif
        stop(AXIS_FAULT_CONFIG, AXIS_TASK_FAILED);
        return;
    }
    fb.kt_nm_a = axis_torque_from_iq(1.0f);
    axis_current_loop_init();
    applied_v = (axis_dq_t){0};
}

static void control(const axis_cmd_t *cmd)
{
    const float torque = axis_mit_eval(&cmd->mit, axis_encoder_output.position_rad,
                                       axis_encoder_output.speed_rad_s);
    axis_current_cmd.id = 0;
    const float limit = axis_cfg.mit_limit_nm;
    axis_current_cmd.iq = axis_torque_to_iq(axis_clamp(torque, -limit, limit),
                                            axis_current_cfg.current_limit_a);
#ifdef C3_RTT_OBS
    axis_rtt_obs.iq_ref_base_a = axis_current_cmd.iq;
#endif
#ifdef GD_CONSOLE
    axis_current_cmd.iq = axis_voltage_iq_limit(axis_current_cmd.iq,
                                                axis_current_fb.omega_e_rad_s,
                                                axis_current_fb.vbus_v);
#endif
#ifdef C3_RTT_OBS
    axis_rtt_obs.iq_ref_limited_a = axis_current_cmd.iq;
#endif
}

static void calibrate(void)
{
    axis_encoder_calib_fb = (axis_encoder_calib_fb_t){
#if C3_ENCODER_LAYOUT == 2
        .pair = axis_encoder_fb.pair,
#endif
        .pri_raw = axis_encoder_fb.pri_raw, .pri_valid = axis_encoder_fb.pri_valid,
        .sec_raw = axis_encoder_fb.sec_raw, .sec_valid = axis_encoder_fb.sec_valid,
    };
    axis_encoder_calib_loop();
    const axis_encoder_calib_output_t *out = &axis_encoder_calib_output;
    if (out->state != AXIS_ENCODER_CALIB_RUNNING) {
        fb.task_error = out->error;
        stop(AXIS_FAULT_NONE, out->state == AXIS_ENCODER_CALIB_DONE ? AXIS_TASK_PENDING : AXIS_TASK_FAILED);
        return;
    }
    axis_current_fb.theta_e = out->theta_e;
    axis_current_fb.omega_e_rad_s = out->omega_e_rad_s;
    axis_current_cmd = (axis_current_cmd_t){out->id, out->iq};
}

#ifndef GD_CONSOLE
static void identify(void)
{
    const axis_offline_ident_output_t *out = &axis_offline_ident_output;
    const uint16_t angle = out->lock_angle ? ident_angle : axis_current_fb.theta_e;
    axis_offline_ident_fb = (axis_offline_ident_fb_t){
        .current_a = axis_abc_to_dq(axis_current_fb.current, axis_sincos(angle)),
        .voltage_v = applied_v,
        .omega_e_rad_s = axis_current_fb.omega_e_rad_s,
        .valid = axis_encoder_fb.pri_valid,
    };
    axis_offline_ident_loop();
    if (out->state != AXIS_OFFLINE_IDENT_RUNNING) {
        fb.task_error = out->error;
        stop(AXIS_FAULT_NONE, out->state == AXIS_OFFLINE_IDENT_DONE ? AXIS_TASK_PENDING : AXIS_TASK_FAILED);
        return;
    }
    if (out->lock_angle) {
        axis_current_fb.theta_e = ident_angle;
        axis_current_fb.omega_e_rad_s = 0;
    }
    axis_current_cmd = (axis_current_cmd_t){out->id, out->iq};
}

#endif

static void refresh_model(void)
{
    fb.kt_nm_a = axis_torque_from_iq(1.0f);
    atomic_store(&reset_observer, true);
    axis_current_loop_init();
}

// 算法输出在等待期间冻结。只有本中断写入整表和控制器缓存，不需要关中断复制。
static bool apply_result(void)
{
    switch (fb.task) {
    case AXIS_TASK_ZERO:
#ifdef GD_CONSOLE
        return axis_joint_zero(&fb.result.zero);
#else
        return fabsf(axis_encoder_output.speed_rad_s) < 0.05f && axis_encoder_zero(&fb.result.zero);
#endif
    case AXIS_TASK_ENCODER_CALIB: {
        const axis_encoder_calib_result_t *r = &axis_encoder_calib_output.result;
        if (axis_encoder_calib_output.state != AXIS_ENCODER_CALIB_DONE ||
            r->table.length != AXIS_ENCODER_POINTS ||
            !axis_encoder_table_valid(&r->table, axis_encoder_cfg.pole_pairs)) return false;
        axis_encoder_cfg.electrical_zero = r->electrical_zero;
        axis_encoder_cfg.sin2_counts = r->sin2_counts;
        axis_encoder_cfg.cos2_counts = r->cos2_counts;
        axis_encoder_cfg.table = r->table;
#ifdef GD_CONSOLE
        axis_encoder_cfg.pri_reverse=r->pri_reverse;
        if(axis_encoder_cfg.sec_reverse!=r->table.c_reverse){
            axis_encoder_cfg.sec_reverse=r->table.c_reverse;
            axis_encoder_cfg.sec_zero=(uint16_t)-axis_encoder_cfg.sec_zero;
        }
        // A new rotor map changes the count reference.
        axis_joint_reset();
        axis_encoder_fb.pri_valid=false;
#else
        axis_encoder_realign(r->pri_reverse);
#endif
        fb.result.encoder.electrical_zero = axis_encoder_cfg.electrical_zero;
        fb.result.encoder.pri_reverse = axis_encoder_cfg.pri_reverse;
        fb.result.encoder.sec_reverse = axis_encoder_cfg.sec_reverse;
        return true;
    }
    case AXIS_TASK_OFFLINE_IDENT: {
#ifdef GD_CONSOLE
        fb.task_error=gd_ident_commit(&fb.result.motor);
        return fb.task_error==0;
#else
        const axis_offline_ident_result_t *r = &axis_offline_ident_output.result;
        if (axis_offline_ident_output.state != AXIS_OFFLINE_IDENT_DONE ||
            !axis_offline_ident_result_valid(r)) return false;
        axis_current_cfg.resistance_ohm = r->resistance_ohm;
        axis_current_cfg.ld_h = r->ld_h;
        axis_current_cfg.lq_h = r->lq_h;
        axis_current_cfg.flux_wb = r->flux_wb;
        fb.result.motor = *r;
        refresh_model();
        return true;
#endif
    }
    default:
        return false;
    }
}

// Both neutral preload ticks also prime the history after every bridge stop.
static axis_pwm_duty_t staged_duty;


static void stage_pwm(void)
{
#ifdef GD_SCOPE_A
    sample_phase = REBUILD_A;
#else
    sample_phase = axis_next_rebuild(staged_duty, axis_current_output);
#endif
#ifdef GD_DYNAMIC_PAIR
    three_phase_window = gd_three_phase_window(staged_duty) &&
                         gd_three_phase_window(axis_current_output);
#endif
    staged_duty = axis_current_output;
    axis_ops.set_pwm(&axis_current_output);
}

static void dispatch(const input_t *input, bool changed, bool stale)
{
    const axis_cmd_t *cmd = &input->cmd;
    fb.fault_active = atomic_load_explicit(&thermal_trip, memory_order_acquire);
    const axis_fault_t trip = axis_ops.read_pwm_trip();
    if (trip) fb.fault_active |= AXIS_FAULT_BIT(trip);
    bool check_bus = fb.fault_latched != 0;
#ifdef GD_CONSOLE
    check_bus |= fb.state != AXIS_INIT;
#endif
    if (check_bus) {
        const axis_fault_t fault = bus_fault(axis_current_fb.vbus_v);
        if (fault) fb.fault_active |= AXIS_FAULT_BIT(fault);
    }
    if (fb.fault_latched) {
        if (axis_ops.read_pwm_state()) {
            fb.fault_active |= AXIS_FAULT_BIT(AXIS_FAULT_PWM_STATE);
            axis_ops.set_pwm_state(false);
        }
#if !defined(GD_SWEEP) && !defined(GD_CONSOLE)
        if (!axis_encoder_fb.pri_valid || !axis_encoder_fb.sec_valid)
            fb.fault_active |= AXIS_FAULT_BIT(AXIS_FAULT_ENCODER);
#endif
        fb.fault_active |= fb.fault_latched & AXIS_RESET_REQUIRED_MASK;
        fb.fault_latched |= fb.fault_active;
        if (changed && cmd->state == AXIS_INIT && !stale && !fb.fault_active) {
            fb.fault = AXIS_FAULT_NONE;
            fb.fault_latched = 0;
            fb.state = AXIS_INIT;
            init_tick = 0;
        }
        return;
    }
    if (fb.fault_active) {
        fb.fault_latched = fb.fault_active;
        stop((axis_fault_t)__builtin_ctz(fb.fault_active), AXIS_TASK_FAILED);
        return;
    }
    if ((bridge == ON) != axis_ops.read_pwm_state()) {
        stop(AXIS_FAULT_PWM_STATE, AXIS_TASK_FAILED);
        return;
    }
#ifdef GD_CONSOLE
    if ((cmd->zero && cmd->state!=AXIS_IDLE) || (cmd->state!=AXIS_INIT && cmd->state!=AXIS_IDLE && cmd->state!=AXIS_OFFLINE_IDENT && cmd->state!=AXIS_ENCODER_CALIB && cmd->state!=AXIS_MIT)) {
#elif defined(GD_SWEEP)
    if (cmd->zero || (cmd->state!=AXIS_INIT && cmd->state!=AXIS_IDLE && cmd->state!=AXIS_SWEEP)) {
#else
    if ((unsigned)cmd->state > AXIS_OFFLINE_IDENT || (unsigned)cmd->state == 3u ||
        (cmd->zero && cmd->state != AXIS_IDLE)) {
#endif
        stop(AXIS_FAULT_COMMAND, AXIS_TASK_FAILED);
        return;
    }
    // 失能或换序撤销尚未提交的结果。确认后也要在实际写入拍复核实时条件。
    if (fb.task_status == AXIS_TASK_PENDING) {
        if (changed || (cmd->state == AXIS_IDLE && !cmd->zero)) {
            stop(AXIS_FAULT_NONE, AXIS_TASK_INTERRUPTED);
        } else if (stale) {
            stop(AXIS_FAULT_TIMEOUT, AXIS_TASK_FAILED);
        } else if (input->accept_result && cmd->sequence == fb.task_sequence) {
            const axis_fault_t fault = check_inputs(cmd);
            if (fault) stop(fault, AXIS_TASK_FAILED);
            else fb.task_status = apply_result() ? AXIS_TASK_SUCCESS : AXIS_TASK_FAILED;
        }
        return;
    }
    if (fb.state == AXIS_IDLE) {
        const unsigned refresh = atomic_exchange_explicit(&refresh_pending, 0, memory_order_acquire);
        if (refresh & AXIS_REFRESH_GEOMETRY) {
#ifdef GD_CONSOLE
            axis_joint_reset();
            axis_encoder_fb.sec_valid=false;
#else
            if (!axis_encoder_fb.pri_valid || !axis_encoder_fb.sec_valid) {
                axis_refresh(refresh);
                stop(AXIS_FAULT_ENCODER, AXIS_TASK_FAILED);
                return;
            }
            axis_encoder_init(); // 同时刷新 PLL 增益。
#endif
        } else if (refresh & AXIS_REFRESH_PLL) {
            axis_encoder_refresh_pll();
        }
        if (refresh & AXIS_REFRESH_MODEL) refresh_model();
        if (cmd->state == AXIS_IDLE && !cmd->zero) {
            armed = !stale;
            return;
        }
        if (!armed || !changed || stale || cmd->state == AXIS_INIT) return;
        if (cmd->zero) {
            armed = false;
            fb.task_sequence = fb.sequence;
            fb.task = AXIS_TASK_ZERO;
            fb.result.zero = axis_encoder_fb;
            fb.task_error = 0;
            fb.task_status =
#ifdef GD_CONSOLE
                             axis_encoder_fb.sec_valid && axis_joint_stationary()
#else
                             axis_encoder_fb.pri_valid && axis_encoder_fb.sec_valid &&
                             fabsf(axis_encoder_output.speed_rad_s) < 0.05f
#endif
                           ? AXIS_TASK_PENDING : AXIS_TASK_FAILED;
            return;
        }
        start(cmd->state);
        if (fb.state == AXIS_IDLE) return;
    } else if (changed || cmd->state != fb.state) {
        stop(AXIS_FAULT_NONE, AXIS_TASK_INTERRUPTED);
        return;
    }

#ifdef GD_SWEEP
    if (gd_sweep_cancelled()) { stop(AXIS_FAULT_NONE,AXIS_TASK_INTERRUPTED); return; }
#endif
    axis_fault_t fault = stale ? AXIS_FAULT_TIMEOUT : check_inputs(cmd);
    if (fault) {
        stop(fault, AXIS_TASK_FAILED);
        return;
    }
    // 预装中性占空比，等一个 PWM 顶点后再开桥。每拍主输出都必须与预期一致。
    if (bridge == BRIDGE_OFF) {
        stage_pwm();
        bridge = PRELOAD;
        return;
    }
    if (bridge == PRELOAD) {
        stage_pwm();
#ifdef GD_CONSOLE
        gd_permit=fb.state==AXIS_ENCODER_CALIB || fb.state==AXIS_MIT;
#endif
        axis_ops.set_pwm_state(true);
        if (!axis_ops.read_pwm_state()) {
            const axis_fault_t cause = axis_ops.read_pwm_trip();
            stop(cause ? cause : AXIS_FAULT_PWM_STATE, AXIS_TASK_FAILED);
        } else bridge = ON;
        return;
    }
    if (ticks_left == 0) {
        stop(AXIS_FAULT_NONE, AXIS_TASK_FAILED);
        return;
    }
    if (ticks_left != UINT32_MAX) --ticks_left;

#ifdef GD_SWEEP
    if (fb.state==AXIS_SWEEP) {
        if (!gd_sweep_next()) { stop(AXIS_FAULT_NONE,AXIS_TASK_IDLE); return; }
        stage_pwm();
        return;
    }
#endif
#ifdef GD_CONSOLE
    if (fb.state==AXIS_OFFLINE_IDENT) {
        int status=gd_ident_next();
        if (status>0) stage_pwm();
        else {
            fb.task_error=(uint8_t)-status;
            if(status<0) trace_publish(&ident_trace,atomic_load(&ident_trace.meta)&65535u,6,fb.task_error);
            stop(AXIS_FAULT_NONE,status==0 ? AXIS_TASK_PENDING : AXIS_TASK_FAILED);
        }
        return;
    }
#endif
    if (fb.state == AXIS_ENCODER_CALIB) calibrate();
#ifndef GD_CONSOLE
    else if (fb.state == AXIS_OFFLINE_IDENT) identify();
#endif
    else control(cmd);
    if (bridge != ON) return;
    if (!isfinite(axis_current_cmd.id) || !isfinite(axis_current_cmd.iq)) {
        stop(AXIS_FAULT_COMMAND, AXIS_TASK_FAILED);
        return;
    }
    // 顶点 k 采样时才装入 k-1 拍的预装值，刚结束的采样区间使用 k-2 拍电压。
    applied_v = axis_current_voltage_v;
    axis_current_loop();
    if (!isfinite(axis_current_voltage_v.d) || !isfinite(axis_current_voltage_v.q)) {
        stop(AXIS_FAULT_CURRENT, AXIS_TASK_FAILED);
        return;
    }
    stage_pwm();
}

static float sampled_vq;
static axis_rs_interval_t rs_interval;
static float previous_iq;

// 在降采样之前累积，避免仅取每 20 拍中的一拍而混叠 PWM 纹波。
static void integrate_mit(bool active)
{
    const float iq = axis_current_measured_a.q;
    if (active && fb.state == AXIS_MIT && bridge == ON) {
        const float w = axis_encoder_output.omega_e_rad_s;
        axis_resistance_accumulate(&rs_interval, previous_iq, iq, sampled_vq, w,
            axis_current_cfg.flux_wb + axis_current_cfg.ld_h * axis_current_measured_a.d);
    } else {
        rs_interval = (axis_rs_interval_t){0};
    }
    previous_iq = iq;
}

void axis_fast_control(void)
{
    static unsigned previous, age;
    ++fb.fast_tick;
#ifdef C3_RTT_OBS
    axis_rtt_obs.flags = 0;
#endif
#ifdef GD_SWEEP
    gd_sweep_clock(fb.fast_tick);
#endif
    const unsigned seq = atomic_load_explicit(&published, memory_order_acquire);
    const input_t *input = &inputs[seq & 1u];
    const bool fresh = seq != previous;
    previous = seq;
    if (fresh) age = 0;
    else if (age < SLOW_TIMEOUT_TICKS) ++age;
    const bool changed = input->cmd.sequence != fb.sequence;
    fb.sequence = input->cmd.sequence;

    axis_phase_current_t raw;
    axis_ops.read_current(&raw);
#ifdef GD_CONSOLE
    axis_current_fb.vbus_v = filtered_bus(axis_ops.read_vbus());
#else
    axis_current_fb.vbus_v = axis_ops.read_vbus();
#endif
#ifndef GD_VPROBE
    axis_ops.read_enc(&axis_encoder_fb);
#if C3_ENCODER_LAYOUT == 2
    // Do not assume magnetic pole count, plane or mechanical phase.
    if (!axis_encoder_fb.pri_valid) // Simulators may already supply a logical angle.
        axis_encoder_fb.pri_valid = axis_resolve_pair(&axis_encoder_fb);
#endif
#ifdef GD_CONSOLE
    if (config_ok) axis_joint_step();
#else
    if (config_ok && tracking) axis_encoder_loop();
#endif
    axis_current_fb.theta_e = axis_encoder_output.theta_e;
    axis_current_fb.omega_e_rad_s = axis_encoder_output.omega_e_rad_s;
#else
    axis_current_fb.theta_e=0;
    axis_current_fb.omega_e_rad_s=0;
#endif
    if (fb.state == AXIS_INIT) {
        initialize(raw, fresh);
    } else {
        axis_current_fb.current.ia = raw.ia - fb.current_offset.ia;
        axis_current_fb.current.ib = raw.ib - fb.current_offset.ib;
        axis_current_fb.current.ic = raw.ic - fb.current_offset.ic;
        sampled_vq = bridge == ON ? applied_v.q : 0;
        const bool was_on = bridge == ON;
        const bool mit = was_on && fb.state == AXIS_MIT;
        dispatch(input, changed, age >= SLOW_TIMEOUT_TICKS);
        integrate_mit(mit);
#ifdef C3_THERMAL_MODEL_HEADER
        // 仅模型实验版跨慢环窗口保留整数累计量。关桥拍只推进 fast_tick。
        if (was_on && bridge == ON) {
            const axis_dq_t i = axis_current_measured_a;
            const float sq = i.d*i.d + i.q*i.q;
            if (sq < 262144.0f) fb.i2_sum_q14 += (uint32_t)(sq * 16384.0f + 0.5f);
        }
#endif
        // 正常闭环已在控制坐标系中观测。失能和预装期间只按转子角测量。
        if ((fb.state == AXIS_IDLE && !fb.fault_latched) || (bridge != BRIDGE_OFF && !was_on))
            axis_current_observe();
    }
}

#ifdef GD_CONSOLE
// Consume all rotor-frame samples between snapshots. Do not mix bridge states
// or include identification / forced-angle current in the torque estimate.
static float iq_sum;
static unsigned iq_count;
static bool iq_on;
static void sample_torque(void){
    bool on=bridge==ON;
    if(on!=iq_on || iq_count>=2*AXIS_FAST_HZ/AXIS_SLOW_HZ){
        iq_count=0; iq_sum=0; iq_on=on;
    }
    if(fb.fault_latched || !((on && fb.state==AXIS_MIT) ||
                           (bridge==BRIDGE_OFF && fb.state==AXIS_IDLE))){
        iq_count=0; iq_sum=0;
        return;
    }
    iq_sum+=axis_current_measured_a.q;
    ++iq_count;
}
#endif
static void publish_snapshot(void)
{
    snapshot.encoder = axis_encoder_fb;
    snapshot.position_rad = axis_encoder_output.position_rad;
    snapshot.speed_rad_s = axis_encoder_output.speed_rad_s;
    snapshot.vbus_v = axis_current_fb.vbus_v;
    snapshot.current = axis_current_fb.current;
    snapshot.angle = axis_encoder_output.theta_e;
#ifdef GD_CONSOLE
    snapshot.iq_sum=iq_sum; snapshot.iq_count=iq_count;
    iq_sum=0; iq_count=0;
#endif
    snapshot.pwm_enabled = axis_ops.read_pwm_state();
    // Vq 属于本次 ADC 采样前的区间，不用刚刚写入 PWM 预装寄存器的电压。
    snapshot.observer = (axis_resistance_fb_t){
        .observe = bridge == ON && fb.state == AXIS_MIT && snapshot.pwm_enabled,
        .iq_ref_a = axis_current_cmd.iq,
        .current_a = axis_current_measured_a,
        .interval = rs_interval,
        .voltage_q_v = sampled_vq,
        .omega_e_rad_s = axis_encoder_output.omega_e_rad_s,
    };
    rs_interval = (axis_rs_interval_t){0};
    snapshot.state = fb;
    atomic_store_explicit(&snapshot.owner, READY, memory_order_release);
}

// PWM 和消隐更新后调用。保留首拍采样相位，只有故障变化可以替换未读快照。
void axis_fast_feedback(void)
{
#ifdef GD_CONSOLE
    sample_torque();
#endif
    const unsigned slot = atomic_load_explicit(&snapshot.owner, memory_order_acquire);
    if (slot == READING) return;
    const fast_state_t *held = &snapshot.state;
    if (slot == FREE || held->fault_latched != fb.fault_latched ||
        held->fault_active != fb.fault_active)
        publish_snapshot();
}

// 只在持有新快照时更新。无新样本时保留上一拍快环数据，温度和估阻仍独立推进。
static void collect_snapshot(void)
{
    const fast_state_t *s = &snapshot.state;
    axis_fb.sequence = s->sequence;
    axis_fb.fast_tick = s->fast_tick;
#ifdef C3_THERMAL_MODEL_HEADER
    axis_fb.i2_sum_q14 = s->i2_sum_q14;
#endif
    axis_fb.task_sequence = s->task_sequence;
    axis_fb.state = s->state;
    axis_fb.fault = s->fault;
    axis_fb.task = s->task;
    axis_fb.task_status = s->task_status;
    axis_fb.current_offset = s->current_offset;
    axis_fb.kt_nm_a = s->kt_nm_a;
    axis_fb.peak_current_a = s->peak_current_a;
    axis_fb.fault_latched = s->fault_latched;
    axis_fb.fault_active = s->fault_active;
    axis_fb.task_error = s->task_error;
    axis_fb.result = s->result;
    axis_fb.encoder = snapshot.encoder;
    axis_fb.position_rad = snapshot.position_rad;
    axis_fb.speed_rad_s = snapshot.speed_rad_s;
    axis_fb.vbus_v = snapshot.vbus_v;
    axis_fb.pwm_enabled = snapshot.pwm_enabled;
    axis_fb.iq_cmd_a = snapshot.observer.iq_ref_a;
}

#ifdef GD_CONSOLE
// Configurable digital poles at 1 kHz. Invalid samples never enter temperature math.
// Filter the open/short indication separately, report invalid startup via PDO.
_Static_assert(AXIS_SLOW_HZ==1000u, "Recompute NTC pole");
typedef struct { float temp,bad; bool ready; axis_pole_t pole; } ntc_filter_t;
static float ntc_report(float sample,ntc_filter_t *f,float hz)
{
    const float alpha=axis_pole(&f->pole,hz,AXIS_SLOW_HZ);
    bool valid=isfinite(sample);
    if(!f->ready){
        if(!valid)return NAN;
        f->temp=sample;
        f->bad=0;
        f->ready=true;
    }
    f->bad+=alpha*((valid?0.f:1.f)-f->bad);
    if(f->bad>=.5f){ f->ready=false; return NAN; }
    if(valid)f->temp+=alpha*(sample-f->temp);
    return f->temp;
}
#endif

bool axis_collect(void)
{
    const bool available = atomic_exchange_explicit(&snapshot.owner, READING, memory_order_acq_rel) == READY;
    const bool reset = atomic_exchange(&reset_observer, false);
    static bool observer_ready;
    if (reset) {
        init_observer();
        observer_ready = true;
    }
    // No fresh sample breaks the plateau, but the 5 s age clock must keep advancing.
    axis_resistance_fb = available && !reset ? snapshot.observer : (axis_resistance_fb_t){0};
#ifdef GD_CONSOLE
    static ntc_filter_t motor_ntc,driver_ntc;
    const float motor_c=ntc_report(axis_ops.read_motor_temp(),&motor_ntc,axis_current_cfg.mfc);
    const float driver_c=ntc_report(axis_ops.read_driver_temp(),&driver_ntc,axis_current_cfg.bfc);
#else
    const float motor_c = axis_ops.read_motor_temp();
    const float driver_c = axis_ops.read_driver_temp();
#endif
    if (observer_ready) {
        axis_resistance_loop();
        axis_winding_update(&axis_fb.winding, &axis_resistance_output, &axis_resistance_cfg,
                            axis_current_cfg.resistance_ohm, motor_c);
    }

#ifdef C3_THERMAL_MODEL_HEADER
    if (reset) axis_fb.prediction = (axis_thermal_prediction_t){0};
    if (available && !reset && observer_ready && axis_thermal_weights.heat_per_a2 > 0) {
        const uint32_t ticks = snapshot.state.fast_tick - axis_fb.fast_tick;
        const float i2 = axis_mean_i2(snapshot.state.i2_sum_q14 - axis_fb.i2_sum_q14, ticks);
        const bool absolute = axis_resistance_output.updated && !axis_resistance_output.relative &&
                              axis_fb.winding.valid;
        axis_thermal_predict(&axis_fb.prediction, &axis_thermal_weights, ticks * AXIS_FAST_DT, i2, motor_c,
                             absolute ? axis_fb.winding.winding_c : NAN);
    }
#endif

    axis_protection_fb = (axis_protection_fb_t){
        .motor_c = motor_c, .driver_c = driver_c,
        .winding_c = axis_fb.winding.winding_c,
        .winding_valid = axis_fb.winding.valid,
    };
    axis_protection_loop();
    atomic_store_explicit(&thermal_trip, axis_protection_output.active, memory_order_release);
    if (available) collect_snapshot();
#ifdef GD_CONSOLE
    // Pending samples stay immutable until axis_publish authorizes commit.
    if (available && axis_fb.task==AXIS_TASK_OFFLINE_IDENT &&
        axis_fb.task_status==AXIS_TASK_PENDING && !axis_fb.pwm_enabled && !axis_ops.read_pwm_state())
        gd_ident_solve();
#endif
    axis_fb.motor_c = axis_protection_fb.motor_c;
    axis_fb.driver_c = axis_protection_fb.driver_c;
    axis_fb.resistance = axis_resistance_output;
    axis_fb.protection = axis_protection_output;
    if (!available) return false;
    // 扫角和静止辨识使用独立控制角。上报始终使用采样同步的编码器电角度。
    axis_fb.iq_measured_a = axis_abc_to_dq(snapshot.current, axis_sincos(snapshot.angle)).q;
    float torque_iq=axis_fb.iq_measured_a;
#ifdef GD_CONSOLE
    if(snapshot.iq_count)torque_iq=snapshot.iq_sum/snapshot.iq_count;
#endif
    axis_fb.output_torque_nm = axis_torque_from_iq(torque_iq);
    return true;
}

void axis_publish(const axis_cmd_t *cmd, bool accept_result)
{
    const unsigned next = atomic_load_explicit(&published, memory_order_relaxed) + 1;
    input_t *slot = &inputs[next & 1u];
    slot->cmd = *cmd;
    slot->accept_result = accept_result;
    atomic_store_explicit(&published, next, memory_order_release);
    atomic_store_explicit(&snapshot.owner, FREE, memory_order_release);
}
