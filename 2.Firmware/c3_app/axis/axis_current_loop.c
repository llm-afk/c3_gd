#include "axis_current_loop.h"
#ifdef C3_RTT_OBS
#include "axis_rtt_obs.h"
extern volatile float gd_bus_raw;
#endif

axis_current_cmd_t axis_current_cmd;
axis_current_fb_t axis_current_fb;
axis_pwm_duty_t axis_current_output;
axis_dq_t axis_current_voltage_v;
axis_dq_t axis_current_measured_a;

static axis_dq_t kp;
static axis_dq_t ki_half_dt;
static axis_dq_t kaw;
static axis_dq_t integral_v;
static axis_dq_t prev_error_a;
static float voltage_scale;
static float angle_scale;
#ifdef GD_CONSOLE
#include "axis_timing.h"
#include "axis_current_limits.h"
#include <math.h>
_Static_assert(AXIS_FAST_HZ==10000u, "Recompute current pole for new sample rate");
static axis_dq_t pi_feedback;
static axis_pole_t current_pole;
static float filtered_peak_a;
// Filter the nonnegative phase envelope, without cancellation on sign changes.
bool gd_phase_overcurrent(float raw_peak_a)
{
    if (!isfinite(raw_peak_a)) return true;
    filtered_peak_a += current_pole.alpha * (raw_peak_a - filtered_peak_a);
    return filtered_peak_a >= GD_PHASE_TRIP_A;
}
// Exact discrete one-pole -3 dB relation. Update only on a settings change.
float axis_pole(axis_pole_t *p,float hz,float rate)
{
    if(p->hz!=hz){
        float x=hz*(AXIS_TWO_PI_F*.5f)/rate, t=x*x;
        float s=x*(1.f+t*(-1.f/6+t*(1.f/120+t*(-1.f/5040+t/362880))));
        p->alpha=2.f*s/(sqrtf(1.f+s*s)+s);
        p->hz=hz;
    }
    return p->alpha;
}
#endif

#ifdef GD_CONSOLE
// Fraction of the SVPWM linear circle kept as regulation headroom. The circle
// radius is already reduced by cfg->modulation; this reserve keeps the current
// loop off the boundary where the sub-harmonic (5th/7th order) limit cycle forms.
#define AXIS_VOLTAGE_HEADROOM 0.92f

float axis_voltage_iq_limit(float iq_req, float omega_e_rad_s, float vbus_v)
{
    const axis_current_cfg_t *cfg = &axis_current_cfg;
    const float u = vbus_v * voltage_scale * AXIS_VOLTAGE_HEADROOM;
    if (!(u > 0.0f)) return 0.0f;
    // |V|^2 = (we Lq Iq)^2 + (Rs Iq + we flux)^2 <= u^2  ->  a Iq^2 + b Iq + c <= 0
    const float we = omega_e_rad_s;
    const float rs = cfg->resistance_ohm;
    const float lq = cfg->lq_h;
    const float flux = cfg->flux_wb;
    const float a = we * we * lq * lq + rs * rs;
    const float b = 2.0f * rs * we * flux;
    const float c = we * we * flux * flux - u * u;
    const float disc = b * b - 4.0f * a * c;
    if (disc <= 0.0f) return 0.0f; /* above the voltage-limited speed (no field weakening) */
    const float sq = sqrtf(disc);
    const float lo = (-b - sq) / (2.0f * a);
    const float hi = (-b + sq) / (2.0f * a);
    return axis_clamp(iq_req, lo, hi);
}
#endif

void axis_current_loop_init(void)
{
    const axis_current_cfg_t *cfg = &axis_current_cfg;
    const float wd = AXIS_TWO_PI_F * cfg->id_bw_hz;
    const float wq = AXIS_TWO_PI_F * cfg->iq_bw_hz;
    const float rt = cfg->resistance_ohm * cfg->period_s;

    /* Kp = Lω，Ki = Rω。梯形积分每拍使用 Ki × T / 2。 */
    kp = (axis_dq_t){wd * cfg->ld_h, wq * cfg->lq_h};
    ki_half_dt = (axis_dq_t){0.5f * wd * rt, 0.5f * wq * rt};
    kaw.d = axis_clamp(rt / (cfg->ld_h + 0.5f * rt), 0.0f, 1.0f);
    kaw.q = axis_clamp(rt / (cfg->lq_h + 0.5f * rt), 0.0f, 1.0f);
    voltage_scale = cfg->modulation * AXIS_INV_SQRT3_F;
    angle_scale = cfg->pwm_delay_s / AXIS_TWO_PI_F;

#ifdef GD_CONSOLE
    axis_pole(&current_pole,cfg->ifc,AXIS_FAST_HZ);
    pi_feedback = (axis_dq_t){0};
    filtered_peak_a = 0.f;
#endif
    integral_v = (axis_dq_t){0};
    axis_current_voltage_v = (axis_dq_t){0};
    axis_current_measured_a = (axis_dq_t){0};
    prev_error_a = (axis_dq_t){0};
    axis_current_output = (axis_pwm_duty_t){0.5f, 0.5f, 0.5f};
}

axis_sincos_t axis_current_observe(void)
{
    const axis_sincos_t trig = axis_sincos(axis_current_fb.theta_e);
    axis_current_measured_a = axis_abc_to_dq(axis_current_fb.current, trig);
    return trig;
}

void axis_current_loop(void)
{
    const axis_current_cfg_t *cfg = &axis_current_cfg;
    const axis_current_fb_t *fb = &axis_current_fb;
    const axis_dq_t ref_a = {axis_current_cmd.id, axis_current_cmd.iq};

    /* 反馈用采样时刻的角度。目标电流按矢量等比例限幅。 */
    axis_sincos_t trig = axis_current_observe();
    const axis_dq_t current = axis_current_measured_a;
    const axis_dq_t target = axis_limit_dq(ref_a, cfg->current_limit_a);
#ifdef GD_CONSOLE
    // Configurable digital -3 dB pole. Keep instantaneous samples for protection and feedforward.
    const float alpha=current_pole.alpha;
    pi_feedback.d+=alpha*(current.d-pi_feedback.d);
    pi_feedback.q+=alpha*(current.q-pi_feedback.q);
    const axis_dq_t error = {target.d - pi_feedback.d, target.q - pi_feedback.q};
#else
    const axis_dq_t error = {target.d - current.d, target.q - current.q};
#endif

    integral_v.d += ki_half_dt.d * (error.d + prev_error_a.d);
    integral_v.q += ki_half_dt.q * (error.q + prev_error_a.q);
    prev_error_a = error;

    /* PI 输出叠加交叉耦合与反电动势前馈。解耦项用参考电流（而非瞬时测量
     * 电流），避免把测量噪声乘 ω 注回电压，也减少积分器在高速下的抖动。 */
    const float omega = fb->omega_e_rad_s;
    axis_dq_t request_v = {
        .d = kp.d * error.d + integral_v.d - omega * cfg->lq_h * target.q,
        .q = kp.q * error.q + integral_v.q + omega * (cfg->ld_h * target.d + cfg->flux_wb),
    };

#ifdef GD_CONSOLE
    // Phase polarity soft transition within +/-0.8 A. Apply before vector
    // limiting so back-calculation sees the complete voltage request.
    if(cfg->dead_enable && cfg->dead_ns>0.f){
        const axis_phase_current_t polarity={
            axis_clamp(fb->current.ia*1.25f,-1.f,1.f),
            axis_clamp(fb->current.ib*1.25f,-1.f,1.f),
            axis_clamp(fb->current.ic*1.25f,-1.f,1.f)};
        const axis_dq_t bias=axis_abc_to_dq(polarity,trig);
        const float trim=fb->vbus_v*cfg->dead_ns*(1.e-9f*AXIS_FAST_HZ);
        request_v.d+=trim*bias.d;
        request_v.q+=trim*bias.q;
    }
#endif
    /* 电压矢量限幅，回算差值抑制积分饱和。 */
    const axis_dq_t applied_v = axis_limit_dq(request_v, fb->vbus_v * voltage_scale);
    axis_current_voltage_v = applied_v;
    const float aw_d = kaw.d * (applied_v.d - request_v.d);
    const float aw_q = kaw.q * (applied_v.q - request_v.q);
    integral_v.d += aw_d;
    integral_v.q += aw_q;
#ifdef C3_RTT_OBS
    axis_rtt_obs.theta_e = fb->theta_e;
    axis_rtt_obs.omega_e_rad_s = fb->omega_e_rad_s;
    axis_rtt_obs.vbus_v = fb->vbus_v;
    axis_rtt_obs.vbus_raw_v = gd_bus_raw;
    axis_rtt_obs.id_measured_a = current.d;
    axis_rtt_obs.iq_measured_a = current.q;
    axis_rtt_obs.vd_request_v = request_v.d;
    axis_rtt_obs.vq_request_v = request_v.q;
    axis_rtt_obs.vd_applied_v = applied_v.d;
    axis_rtt_obs.vq_applied_v = applied_v.q;
    axis_rtt_obs.integral_d_v = integral_v.d;
    axis_rtt_obs.integral_q_v = integral_v.q;
    axis_rtt_obs.antiwindup_d_v = aw_d;
    axis_rtt_obs.antiwindup_q_v = aw_q;
    axis_rtt_obs.flags = C3_RTT_OBS_VALID;
#endif

    /* 延迟补偿只作用于逆 Park。 */
    const uint16_t pwm_angle = axis_advance_angle(fb->theta_e, omega * angle_scale);
    if (pwm_angle != fb->theta_e) {
        trig = axis_sincos(pwm_angle);
    }

    const float inv_vbus = 1.0f / fb->vbus_v;
    const axis_dq_t normalized = {applied_v.d * inv_vbus, applied_v.q * inv_vbus};
    axis_current_output = axis_svpwm(normalized, trig);
}
