#include "axis_resistance.h"
#include <math.h>
#include "axis_timing.h"

axis_resistance_fb_t axis_resistance_fb;
axis_resistance_output_t axis_resistance_output;

typedef struct {
    float iq, voltage, speed;
    uint32_t tick;
} plateau_t;

typedef struct {
    axis_resistance_motor_t motor;
    unsigned hz, tick, age, filter_tick;
    unsigned last_candidate, stable, samples, count, index, windows;
    float reference, previous_iq, elapsed, angle_goal, sum_iq, sum_v, sum_speed;
    float candidates[5], travel_abs;
    struct {
        unsigned n, index, last;
        float iq, base_r, bias, residual[3];
        bool anchored;
    } hold;
    plateau_t a, b;
} observer_t;

static observer_t obs;

void axis_resistance_init(const axis_resistance_motor_t *motor)
{
    obs = (observer_t){.motor = *motor, .hz = (unsigned)(1.0f / motor->period_s + 0.5f)};
    axis_resistance_output = (axis_resistance_output_t){0};
}

static float median(const float *values, int n)
{
    float v[5];
    for (int j = 0; j < n; ++j) {
        int i = j;
        while (i && v[i - 1] > values[j]) {
            v[i] = v[i - 1];
            --i;
        }
        v[i] = values[j];
    }
    return v[n / 2];
}

static void publish(float target, bool relative)
{
    axis_resistance_output_t *out = &axis_resistance_output;
    if (!out->valid || out->relative != relative) out->effective_ohm = target;
    else if (relative) {
        const float step = 0.0004f * obs.motor.nominal_ohm;
        out->effective_ohm += axis_clamp(0.1f * (target - out->effective_ohm), -step, step);
    }
    out->relative = relative;
    out->valid = true;
    out->raw_ohm = target;
    out->updated = true;
    out->delta_ohm = relative ? target - obs.hold.base_r : 0;
}

// 三个电流平台在同一电流极性、近似相同转速下作差，消除固定压降和一阶慢漂。
static void accept_window(plateau_t c)
{
    const axis_resistance_cfg_t *cfg = &axis_resistance_cfg;
    if (obs.windows &&
        (obs.b.iq * c.iq <= 0 || fabsf(obs.b.speed - c.speed) > 4.0f || c.tick - obs.b.tick > obs.hz * 3 / 2))
        obs.windows = 0;
    const float same = axis_clamp(0.2f * cfg->min_step_a, 0, 0.5f);
    if (obs.windows && fabsf(c.iq - obs.b.iq) < same) {
        obs.b = c;
        return;
    }
    if (obs.windows == 2 && fabsf(obs.a.speed - c.speed) <= 4.0f) {
        const float f = (float)(obs.b.tick - obs.a.tick) / (float)(c.tick - obs.a.tick);
        const float di = obs.b.iq - (obs.a.iq + f * (c.iq - obs.a.iq));
        const float du = obs.b.voltage - (obs.a.voltage + f * (c.voltage - obs.a.voltage));
        // 不要求两端电流相等。中间点相对时间插值直线必须有足够激励。
        // 按磁链可能有 5% 偏差估算残余反电势，限制其占标称差分压降的比例。
        const float dw = obs.b.speed - (obs.a.speed + f * (c.speed - obs.a.speed));
        if (fabsf(di) >= cfg->min_step_a &&
            fabsf(dw * obs.motor.flux_wb) <= 0.4f * fabsf(di) * obs.motor.nominal_ohm) {
            const float r = du / di;
            if (r >= 0.5f * obs.motor.nominal_ohm && r <= 2.0f * obs.motor.nominal_ohm) {
                obs.candidates[obs.index] = r;
                obs.index = (obs.index + 1) % 5;
                if (obs.count < 5) ++obs.count;
                obs.last_candidate = obs.tick;
                ++axis_resistance_output.accepted;
                if (obs.count == 5) {
                    publish(median(obs.candidates, 5), false);
                    obs.age = 0;
                }
            }
        }
    }
    obs.a = obs.b;
    obs.b = c;
    if (obs.windows < 2) ++obs.windows;
}

// 恒流无法同时辨识绝对电阻与逆变器压降。以起始 3 窗的中位残差消除固定压降，
// 仅跟踪同一静止平台的电阻变化。相对结果不得回灌 A-B-A 候选或更新 RAM Rs。
static void track_hold(plateau_t w, float travel)
{
    const axis_resistance_cfg_t *cfg = &axis_resistance_cfg;
    const axis_resistance_output_t *out = &axis_resistance_output;
    const float nominal = obs.motor.nominal_ohm;
    if (travel > 0.2f || fabsf(w.iq) < cfg->min_current_a ||
        fabsf(w.iq) * nominal < 0.32f || !isfinite(w.voltage) || w.voltage*w.iq <= 0) {
        obs.hold.n = 0;
        return;
    }
    if (!obs.hold.n || w.tick - obs.hold.last > obs.hz / 4 || fabsf(w.iq - obs.hold.iq) > 0.15f) {
        // 只使用上次电气结果。没有有效基准时，RAM Rs 仅为相对轨迹的起点。
        obs.hold.iq = w.iq;
        obs.hold.base_r = out->valid ? out->raw_ohm : nominal;
        obs.hold.n = obs.hold.index = 0;
        obs.hold.anchored = false;
    }
    obs.hold.last = w.tick;
    obs.hold.residual[obs.hold.index] = w.voltage - obs.hold.base_r*w.iq;
    obs.hold.index = (obs.hold.index + 1) % 3;
    if (obs.hold.n < 3) ++obs.hold.n;
    if (obs.hold.n < 3) return;
    const float residual = median(obs.hold.residual, 3);
    const bool first = !obs.hold.anchored;
    if (first) {
        obs.hold.bias = residual;
        obs.hold.anchored = true;
    }
    const float estimate = obs.hold.base_r + (residual - obs.hold.bias)/obs.hold.iq;
    if (!isfinite(estimate) || estimate <= 0) return;
    // 保留短平台积累的差分激励，长时间恒流后重新收集。
    if (obs.tick - obs.last_candidate > 2 * obs.hz)
        obs.count = obs.index = 0;
    obs.age = 0;
    publish(estimate, true);
    axis_resistance_output.new_hold = first;
}

void axis_resistance_loop(void)
{
    const axis_resistance_fb_t *in = &axis_resistance_fb;
    axis_resistance_output_t *out = &axis_resistance_output;
    const axis_resistance_motor_t *m = &obs.motor;
    const float previous = obs.previous_iq;
    obs.previous_iq = in->current_a.q;
    out->updated = out->new_hold = false;
    ++obs.tick;
    if (obs.age < 5 * obs.hz && ++obs.age == 5 * obs.hz) {
        obs.count = obs.index = obs.windows = 0;
        out->valid = out->relative = false;
        obs.hold.n = 0;
    }
    if (++obs.filter_tick >= obs.hz / 10) {
        obs.filter_tick = 0;
        out->age_s = (float)obs.age * m->period_s;
        if (in->observe && out->valid && !out->relative) {
            const float step = 0.0004f * m->nominal_ohm;
            out->effective_ohm += axis_clamp(0.1f * (out->raw_ohm - out->effective_ohm), -step, step);
        }
    }
    if (!in->observe || fabsf(in->iq_ref_a) < axis_resistance_cfg.min_current_a ||
        !isfinite(in->iq_ref_a + in->current_a.q + in->current_a.d + in->voltage_q_v + in->omega_e_rad_s)) {
        obs.windows = obs.samples = obs.stable = 0;
        return;
    }
    if (fabsf(in->iq_ref_a - obs.reference) > 0.15f || fabsf(in->current_a.d) > 1.5f ||
        fabsf(in->current_a.q - in->iq_ref_a) > 1.5f) {
        obs.reference = in->iq_ref_a;
        obs.samples = obs.stable = 0;
        return;
    }
    if (obs.stable < obs.hz / 100) {
        ++obs.stable;
        return;
    }
    const axis_rs_interval_t *x = &in->interval;
    // 无积分的单拍输入用于直接以观测频率采样的移植平台。
    const float dt = x->ticks ? AXIS_FAST_DT : m->period_s;
    const float span = x->ticks ? dt * x->ticks : dt;
    const float angle = dt * (x->ticks ? x->speed : in->omega_e_rad_s);
    const float path = dt * (x->ticks ? x->travel : fabsf(in->omega_e_rad_s));
    const float iq = x->ticks ? x->iq : in->current_a.q;
    const float delta = x->ticks ? x->delta_iq : in->current_a.q - previous;
    const float v = x->ticks ? x->vq_compensated :
        in->voltage_q_v - in->omega_e_rad_s * (m->flux_wb + m->ld_h * in->current_a.d);
    if (!isfinite(iq + v + delta + angle + path) || span > 3*m->period_s) {
        obs.windows = obs.samples = obs.stable = 0;
        return;
    }
    if (obs.samples++ == 0) {
        obs.elapsed = obs.angle_goal = 0;
        obs.sum_iq = obs.sum_v = obs.sum_speed = obs.travel_abs = 0;
    }
    // 近静止取 40 ms。转动时按整段 60 电角度平均六次谐波，
    // 转速足够时取整电周期，消除低阶位置相关误差。末段按时间比例截取。
    const float travel = fabsf(obs.sum_speed + angle);
    if (!obs.angle_goal && obs.elapsed + span >= 0.04f - 1e-6f && travel > 0.04f) {
        const float sector = travel >= AXIS_TWO_PI_F ? AXIS_TWO_PI_F : AXIS_TWO_PI_F / 6;
        if (!(travel < AXIS_TWO_PI_F * AXIS_FAST_HZ * 0.05f)) {
            obs.samples = obs.windows = 0;
            return;
        }
        obs.angle_goal = (float)(unsigned)(travel / sector) * sector;
        if (obs.angle_goal < travel) obs.angle_goal += sector;
    }
    float fraction = 1;
    if (obs.angle_goal && travel >= obs.angle_goal && fabsf(angle) > 0)
        fraction = axis_clamp((obs.angle_goal - fabsf(obs.sum_speed)) / fabsf(angle), 0, 1);
    obs.elapsed += span * fraction;
    obs.sum_iq += dt * iq * fraction;
    obs.sum_speed += angle * fraction;
    obs.travel_abs += path * fraction;
    obs.sum_v += (dt * v - m->lq_h * delta) * fraction;
    if (obs.elapsed < 0.04f - 1e-6f) return;
    if (obs.elapsed > 1.1f || obs.travel_abs - fabsf(obs.sum_speed) > 0.2f) {
        obs.samples = obs.windows = 0;
        return;
    }
    if (travel < obs.angle_goal) return;
    const float inv = 1.0f / obs.elapsed;
    plateau_t window = {obs.sum_iq * inv, obs.sum_v * inv, obs.sum_speed * inv,
                        obs.tick - obs.samples / 2};
    accept_window(window);
    track_hold(window, obs.travel_abs);
    obs.samples = 0;
}
