#include "axis_encoder.h"
#include "axis_misc.h"
#include "axis_counts.h"

axis_encoder_fb_t axis_encoder_fb;
axis_encoder_output_t axis_encoder_output;

static struct {
    bool initialized;
    uint16_t last_angle, last_raw;
    int64_t position_counts;
    float phase_error;
    float counts_per_tick;
    float phase_gain;
    float speed_gain;
    float joint_rad_per_count;
    float joint_speed_scale;
    float electrical_speed_scale;
} enc;

static uint16_t align_direction(uint16_t raw, bool reverse)
{
    return reverse ? (uint16_t)(0u - raw) : raw;
}

static uint16_t corrected(uint16_t angle)
{
    const axis_encoder_cfg_t *c = &axis_encoder_cfg;
    if (c->table.length == AXIS_ENCODER_POINTS)
    {
        const uint16_t base = axis_encoder_table_correct(&c->table, angle);
        if (!axis_encoder_paired(&c->table)) return base;
        float x[4], error = 0;
        axis_encoder_basis(angle, axis_encoder_fb.sec_raw, x);
        for (unsigned i = 0; i < 4; i++) error += c->table.pair_q6[i] * x[i];
        return (uint16_t)(base - (int)(error / 64.f + (error >= 0 ? .5f : -.5f)));
    }
    if (c->sin2_counts == 0 && c->cos2_counts == 0) return angle;
    const axis_sincos_t v = axis_sincos((uint16_t)(2u * angle));
    return (uint16_t)(angle - (int)(c->sin2_counts*v.sin + c->cos2_counts*v.cos));
}

static uint16_t electrical_angle(uint16_t angle)
{
    const uint16_t delta = (uint16_t)(angle - axis_encoder_cfg.electrical_zero);
    return (uint16_t)((uint32_t)delta * axis_encoder_cfg.pole_pairs);
}

// 主副齿数约成 p/q。主轴每多一圈，副轴所在的 q 个等分格前进 p 格。
// 辗转相除时同时求出前进一格对应的主轴圈数，避免中断枚举最多 65535 圈。
static int64_t restore_position_counts(uint16_t pri_raw, uint16_t sec_raw, int64_t *period)
{
    const axis_encoder_cfg_t *cfg = &axis_encoder_cfg;
    const uint16_t pri = (uint16_t)(pri_raw - cfg->pri_zero);
    const uint16_t sec = (uint16_t)(sec_raw - cfg->sec_zero);
    uint32_t a = cfg->pri_teeth, b = cfg->sec_teeth;
    int32_t x = 1, y = 0;
    while (b) {
        const int32_t next = x - (int32_t)(a / b) * y;
        const uint32_t rem = a % b;
        a = b;
        b = rem;
        x = y;
        y = next;
    }
    const uint32_t p = cfg->pri_teeth / a, q = cfg->sec_teeth / a;
    const uint32_t step = (uint32_t)(x < 0 ? x + (int32_t)q : x);
    *period = (int64_t)q * 65536;

    // 先减去圈内位置，再按最近格选圈。负差同样向下取整，恰好半格取较小圈号。
    const int64_t diff = (int64_t)sec * q - (int64_t)pri * p;
    const uint16_t fraction = (uint16_t)diff;
    int32_t bin = (int32_t)((diff - fraction) / 65536) % (int32_t)q;
    if (bin < 0) bin += (int32_t)q;
    const uint32_t lower = (uint32_t)bin * step % q;
    const uint32_t upper = (lower + step) % q;
    const bool up = fraction > 32768u || (fraction == 32768u && upper < lower);
    const int64_t position = (int64_t)(up ? upper : lower) * 65536 + pri;
    return position >= *period / 2 ? position - *period : position;
}

void axis_encoder_refresh_pll(void)
{
    const float dt = axis_encoder_cfg.period_s;
    // 临界阻尼二阶 PLL。将速度的 -3 dB 带宽换算为自然频率。
    const float z = AXIS_TWO_PI_F * axis_encoder_cfg.pll_bw_hz * dt * 1.553774f;
    const float g = 1.0f / (1.0f + 0.5f * z);

    enc.phase_gain = 2.0f * z * g * g;
    enc.speed_gain = z * z * g * g;
}

void axis_encoder_init(void)
{
    enc.initialized = false;
    if (!axis_encoder_fb.pri_valid || !axis_encoder_fb.sec_valid) return;

    const uint16_t pri = align_direction(axis_encoder_fb.pri_raw, axis_encoder_cfg.pri_reverse);
    const uint16_t sec = align_direction(axis_encoder_fb.sec_raw, axis_encoder_cfg.sec_reverse);
    const float dt = axis_encoder_cfg.period_s;
    const float rad_per_count = AXIS_TWO_PI_F / 65536.0f;

    enc.last_angle = corrected(pri);
    enc.last_raw = pri;
    int64_t period;
    enc.position_counts = restore_position_counts(pri, sec, &period);
    enc.phase_error = 0.0f;
    enc.counts_per_tick = 0.0f;
    axis_encoder_refresh_pll();
    enc.joint_rad_per_count = rad_per_count / axis_encoder_cfg.gear_ratio;
    enc.joint_speed_scale = enc.joint_rad_per_count / dt;
    enc.electrical_speed_scale = rad_per_count * axis_encoder_cfg.pole_pairs / dt;
    axis_encoder_output = (axis_encoder_output_t){0};
    axis_encoder_output.theta_e = electrical_angle(enc.last_angle);
    axis_encoder_output.position_rad = axis_count_float(enc.position_counts) * enc.joint_rad_per_count;
    enc.initialized = true;
}

bool axis_encoder_position_consistent(void)
{
    if (!enc.initialized || !axis_encoder_fb.pri_valid || !axis_encoder_fb.sec_valid) return false;

    const axis_encoder_cfg_t *cfg = &axis_encoder_cfg;
    const uint16_t sec = align_direction(axis_encoder_fb.sec_raw, cfg->sec_reverse);
    int64_t period;
    const int64_t restored = restore_position_counts(enc.last_raw, sec, &period);
    return axis_same_position(restored, enc.position_counts, period);
}

void axis_encoder_realign(bool reverse)
{
    if (axis_encoder_cfg.pri_reverse != reverse) {
        axis_encoder_cfg.pri_zero = (uint16_t)(0u - axis_encoder_cfg.pri_zero);
        enc.position_counts = -enc.position_counts;
        axis_encoder_cfg.pri_reverse = reverse;
    }
    enc.last_raw = align_direction(axis_encoder_fb.pri_raw, reverse);
    enc.last_angle = corrected(enc.last_raw);
    enc.phase_error = enc.counts_per_tick = 0;
    axis_encoder_output.theta_e = electrical_angle(enc.last_angle);
    axis_encoder_output.omega_e_rad_s = axis_encoder_output.speed_rad_s = 0;
    axis_encoder_output.position_rad = axis_count_float(enc.position_counts) * enc.joint_rad_per_count;
}

bool axis_encoder_zero(const axis_encoder_fb_t *reference)
{
    if (!reference->pri_valid || !reference->sec_valid ||
        !axis_encoder_fb.pri_valid || !axis_encoder_fb.sec_valid) return false;
    axis_encoder_cfg.pri_zero = align_direction(reference->pri_raw, axis_encoder_cfg.pri_reverse);
    axis_encoder_cfg.sec_zero = align_direction(reference->sec_raw, axis_encoder_cfg.sec_reverse);
    axis_encoder_init();
    return true;
}

void axis_encoder_loop(void)
{
    if (!enc.initialized) {
        axis_encoder_init();
        return;
    }
    if (!axis_encoder_fb.pri_valid || (axis_encoder_paired(&axis_encoder_cfg.table) && !axis_encoder_fb.sec_valid)) {
        // 保持输出，下一帧的增量会覆盖丢失的采样周期。
        enc.phase_error -= enc.counts_per_tick;
        return;
    }
    const uint16_t raw = align_direction(axis_encoder_fb.pri_raw, axis_encoder_cfg.pri_reverse);
    const uint16_t angle = corrected(raw);
    axis_encoder_output.theta_e = electrical_angle(angle);

    // 跨过零码时仍按最短方向累加，避免多圈位置在浮点累加中丢失小增量。
    const int32_t delta = (int32_t)(uint16_t)(angle - enc.last_angle + 32768) - 32768;
    enc.last_angle = angle;
    enc.position_counts += (int32_t)(uint16_t)(raw - enc.last_raw + 32768) - 32768;
    enc.last_raw = raw;

    // PLL 只跟踪本拍预测误差，速度单位为码/拍。
    enc.phase_error += (float)delta - enc.counts_per_tick;
    enc.counts_per_tick += enc.speed_gain * enc.phase_error;
    enc.phase_error -= enc.phase_gain * enc.phase_error;

    axis_encoder_output.position_rad = axis_count_float(enc.position_counts) * enc.joint_rad_per_count;
    axis_encoder_output.speed_rad_s = enc.counts_per_tick * enc.joint_speed_scale;
    axis_encoder_output.omega_e_rad_s = enc.counts_per_tick * enc.electrical_speed_scale;
}
