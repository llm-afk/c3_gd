#include "axis_offline_ident.h"
#include "axis_trace.h"
axis_trace_t ident_trace;
_Atomic unsigned ident_points[IDENT_SAMPLES];
static unsigned trace_ticks, trace_count;
#include <math.h>

axis_offline_ident_cmd_t axis_offline_ident_cmd;
axis_offline_ident_fb_t axis_offline_ident_fb;
axis_offline_ident_output_t axis_offline_ident_output;

typedef struct {
    enum { SETTLE, RESISTANCE, LD, LQ, ACCEL, COAST, BRAKE } stage;
    unsigned tick, cycle, steady, plateau_ticks;
    float u, i, du, di, speed, rs_slope;
    axis_dq_t previous;
    axis_offline_ident_result_t result;
} experiment_t;
static experiment_t exp_data;

// 阶段完成和主任务准备应用结果时都要检查，约束只在这里维护。
static bool resistance_valid(float r) { return r > 0 && r < 10; }
static bool inductance_valid(float l) { return l > 0 && l < .1f; }
static bool flux_valid(float flux) { return flux > 0 && flux < 1; }

bool axis_offline_ident_result_valid(const axis_offline_ident_result_t *r)
{
    return resistance_valid(r->resistance_ohm) && inductance_valid(r->ld_h) &&
           inductance_valid(r->lq_h) && flux_valid(r->flux_wb);
}

void axis_offline_ident_init(void)
{
    exp_data = (experiment_t){0};
    trace_ticks = trace_count = 0;
    axis_offline_ident_output = (axis_offline_ident_output_t){.lock_angle = true};
}

static void stop(axis_offline_ident_error_t error)
{
    axis_offline_ident_output = (axis_offline_ident_output_t){
        .state = error == AXIS_IDENT_OK ? AXIS_OFFLINE_IDENT_DONE : AXIS_OFFLINE_IDENT_FAILED,
        .error = error,
    };
    trace_publish(&ident_trace, trace_count, exp_data.stage, error);
    if (error == AXIS_IDENT_OK) axis_offline_ident_output.result = exp_data.result;
}

static void next_stage(unsigned stage)
{
    if (stage == LD) atomic_store(&ident_trace.result[0], exp_data.result.resistance_ohm);
    if (stage == LQ) atomic_store(&ident_trace.result[1], exp_data.result.ld_h);
    if (stage == ACCEL) atomic_store(&ident_trace.result[2], exp_data.result.lq_h);
    if (stage == BRAKE && flux_valid(exp_data.result.flux_wb))
        atomic_store(&ident_trace.result[3], exp_data.result.flux_wb);
    exp_data.stage = stage;
    trace_publish(&ident_trace, trace_count, stage, 0);
    exp_data.tick = 0;
    exp_data.u = exp_data.i = exp_data.du = exp_data.di = 0;
}

static void measure_resistance(experiment_t *e, float dt, float amp)
{
    axis_offline_ident_output_t *out = &axis_offline_ident_output;
    const axis_dq_t i = axis_offline_ident_fb.current_a;
    const axis_dq_t v = axis_offline_ident_fb.voltage_v;

    // 4 个等长段，高-低-低-高。对称采样抵消固定压降和线性慢漂。
    // 每段前 10 ms 留给电流环，后半段两侧各 2 ms 线性加权，抑制端点噪声。
    const unsigned n = e->plateau_ticks;
    const unsigned segment = (e->tick - 1) / n;
    const unsigned k = (e->tick - 1) % n;
    const bool high = segment == 0 || segment == 3;
    out->id = high ? amp : amp * 0.4f;
    if (k >= n / 2) {
        const float edge = (float)(k - n/2 + 1 < n - k ? k - n/2 + 1 : n - k);
        const float weight = (high ? 1 : -1) * axis_clamp(edge * dt / 0.002f, 0, 1);
        e->u += weight * v.d;
        e->i += weight * 0.5f * (i.d + e->previous.d);
        e->di += weight * (i.d - e->previous.d);
    }
    if (e->tick >= 4*n) {
        if (e->i * dt < 0.005f * amp) {
            stop(AXIS_IDENT_RESISTANCE);
            return;
        }
        e->rs_slope = e->di / (dt * e->i);
        e->result.resistance_ohm = e->u / e->i;
        if (!resistance_valid(e->result.resistance_ohm)) {
            stop(AXIS_IDENT_RESISTANCE);
            return;
        }
        next_stage(LD);
    }
}

static void measure_inductance(experiment_t *e, float dt, float amp)
{
    axis_offline_ident_output_t *out = &axis_offline_ident_output;
    const axis_dq_t i = axis_offline_ident_fb.current_a;
    const axis_dq_t v = axis_offline_ident_fb.voltage_v;

    // 对 u - Ri 和每拍电流增量做同频正交投影，避免直接对含噪电流求导。
    const bool d = e->stage == LD;
    const unsigned n = e->cycle;
    const axis_sincos_t ref = axis_sincos((uint16_t)((e->tick % n) * 65536u / n));
    const float ac = amp < 5 ? amp : 5;
    if (d) out->id = ac * ref.sin;
    else out->iq = ac * ref.sin;
    if (e->tick > 4 * n) {
        const float now = d ? i.d : i.q;
        const float last = d ? e->previous.d : e->previous.q;
        const float u = (d ? v.d : v.q) - e->result.resistance_ohm * (now + last) * 0.5f;
        e->u += u * ref.sin;
        e->du += u * ref.cos;
        e->i += (now - last) * ref.sin;
        e->di += (now - last) * ref.cos;
    }
    // 高频时保留约 20 ms 有效积分，低频仍取 12 周期。按整周期结束。
    const unsigned cycles = 4 + (e->plateau_ticks > 12*n ? (e->plateau_ticks+n-1)/n : 12);
    if (e->tick >= cycles * n) {
        const float norm = e->i * e->i + e->di * e->di;
        const axis_offline_ident_error_t failure = d ? AXIS_IDENT_LD : AXIS_IDENT_LQ;
        if (norm < 25.0f * ac * ac) {
            stop(failure);
            return;
        }
        float l = dt * (e->u * e->i + e->du * e->di) / norm;
        if (!inductance_valid(l)) {
            stop(failure);
            return;
        }
        if (d) {
            e->result.ld_h = l;
            // 得到实测 Ld 后再扣除平台残余电感压降。
            e->result.resistance_ohm -= l * e->rs_slope;
            if (!resistance_valid(e->result.resistance_ohm)) {
                stop(AXIS_IDENT_RESISTANCE);
                return;
            }
            atomic_store(&ident_trace.result[0], e->result.resistance_ohm);
        } else e->result.lq_h = l;
        next_stage(d ? LQ : ACCEL);
    }
}

static void measure_flux(experiment_t *e, float t, float dt, float amp)
{
    axis_offline_ident_output_t *out = &axis_offline_ident_output;
    const axis_dq_t i = axis_offline_ident_fb.current_a;
    const axis_dq_t v = axis_offline_ident_fb.voltage_v;
    const float w = axis_offline_ident_fb.omega_e_rad_s;

    if (e->stage == ACCEL) {
        // 只在空载下测磁链。限制加速电流和加速时间，速度不足则直接减速退出。
        out->iq = axis_clamp((135.0f - e->speed) * 0.02f, 0, amp < 2 ? amp : 2);
        if (e->speed >= 95.0f) next_stage(COAST);
        else if (t >= 0.20f) {
            out->error = AXIS_IDENT_NO_SPEED;
            next_stage(BRAKE);
        }
    } else if (e->stage == COAST) {
        // 零电流指令滑行，避开带载死区压降。对 q 轴方程积分，扣除电感储能项。
        if (t > 0.003f) {
            // 两端渐入渐出，避免把两个 ADC 单点的误差直接带入磁链。
            const float weight = axis_clamp((t < 0.0165f ? t - 0.003f : 0.030f - t) / 0.002f, 0, 1);
            const float uq = v.q - e->result.resistance_ohm * (i.q + e->previous.q) * 0.5f
                - w * e->result.ld_h * i.d - e->result.lq_h * (i.q - e->previous.q) / dt;
            e->u += weight * uq;
            e->i += weight * w;
        }
        if (t >= 0.03f || e->speed < 25) {
            if (e->i * dt > 0.15f)
                e->result.flux_wb = e->u / e->i;
            next_stage(BRAKE);
        }
    } else {
        const float limit = amp < 1.5f ? amp : 1.5f;
        out->iq = axis_clamp(-0.01f * e->speed, -limit, limit);
        if (t >= 0.15f) {
            if (fabsf(e->speed) >= 10) stop(AXIS_IDENT_BRAKE);
            else if (out->error) stop(out->error);
            else if (!flux_valid(e->result.flux_wb)) stop(AXIS_IDENT_FLUX);
            else stop(AXIS_IDENT_OK);
        }
    }
}

bool axis_offline_ident_valid(const axis_offline_ident_cfg_t *cfg)
{
    if (!(cfg->period_s > 0 && cfg->period_s < .001f && cfg->excitation_hz > 0 &&
          cfg->current_limit_a > 0 && isfinite(cfg->current_limit_a))) return false;
    // 先计算采样频率，避免 20 Hz 下浮点乘法将 1000 拍舍入到上限之外。
    const float n = (1.0f / cfg->period_s) / cfg->excitation_hz;
    return n >= 16 && n <= 1000;
}

void axis_offline_ident_loop(void)
{
    const axis_offline_ident_cfg_t *cfg = &axis_offline_ident_cfg;
    const axis_offline_ident_fb_t *fb = &axis_offline_ident_fb;
    axis_offline_ident_output_t *out = &axis_offline_ident_output;
    experiment_t *e = &exp_data;
    const float dt = cfg->period_s, amp = cfg->current_limit_a;
    const float w = fb->omega_e_rad_s;
    const axis_dq_t v = fb->voltage_v, i = fb->current_a;

    if (!axis_offline_ident_cmd.run) {
        axis_offline_ident_init();
        return;
    }

    if (out->state == AXIS_OFFLINE_IDENT_IDLE) {
        if (!axis_offline_ident_valid(cfg)) {
            stop(AXIS_IDENT_BAD_CONFIG);
            return;
        }
        e->plateau_ticks = (unsigned)(0.02f / dt + 0.5f);
        e->cycle = (unsigned)((1.0f / dt) / cfg->excitation_hz + 0.5f);
        out->state = AXIS_OFFLINE_IDENT_RUNNING;
    }
    if (out->state != AXIS_OFFLINE_IDENT_RUNNING) return;

    // PLL 单拍尖峰不作为静止依据。低通用于判断持续转动，保留独立瞬时上限。
    e->speed += dt / (0.0015f + dt) * (w - e->speed);
    if (!fb->valid || !isfinite(i.d + i.q + v.d + v.q + w)) {
        stop(AXIS_IDENT_BAD_FEEDBACK);
        return;
    }
    if (fabsf(w) > 220 || fabsf(e->speed) > 170 ||
        (e->stage < ACCEL && fabsf(e->speed) > (e->stage == SETTLE ? 80.0f : 35.0f))) {
        stop(AXIS_IDENT_MOTION);
        return;
    }

    // 20 kHz -> trace rate, signed milliamps would clip beyond 32 A. Use 0.01 A.
    if (++trace_ticks == IDENT_DECIMATION) {
        trace_ticks = 0;
        if (trace_count < IDENT_SAMPLES) {
            int d = (int)(axis_clamp(i.d, -327, 327)*100);
            int q = (int)(axis_clamp(i.q, -327, 327)*100);
            atomic_store_explicit(&ident_points[trace_count++],
                                  (uint16_t)d | ((unsigned)(uint16_t)q << 16), memory_order_relaxed);
            trace_publish(&ident_trace, trace_count, e->stage, 0);
        }
    }
    const float t = (float)++e->tick * dt;
    out->lock_angle = e->stage < ACCEL;
    out->id = out->iq = 0;

    if (e->stage == SETTLE) {
        // 对齐时转子可能短暂摆动。单独等待电流和转速连续稳定，期间不参与测量。
        out->id = amp * axis_clamp(t / 0.05f, 0, 1);
        if (t >= 0.05f && fabsf(e->speed) < 12 && fabsf(i.d - amp) < axis_clamp(0.2f * amp, 0.1f, 1.5f)) ++e->steady;
        else e->steady = 0;
        if ((float)e->steady * dt >= 0.02f) next_stage(RESISTANCE);
        else if (t >= 0.35f) stop(AXIS_IDENT_MOTION);
    } else if (e->stage == RESISTANCE) {
        measure_resistance(e, dt, amp);
    } else if (e->stage == LD || e->stage == LQ) {
        measure_inductance(e, dt, amp);
    } else {
        measure_flux(e, t, dt, amp);
    }

    e->previous = i;
}
