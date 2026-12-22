#include "axis_misc.h"

#include <math.h>

enum {
    SINE_INTERVALS = 128, // 四分之一电周的插值区间数
};

// 第一象限正弦表，第 k 项为 sin(k * pi / 256)，含两个端点。
static const float sine_quarter[SINE_INTERVALS + 1] = {
    0.000000000f, 0.012271538f, 0.024541229f, 0.036807223f,
    0.049067674f, 0.061320736f, 0.073564564f, 0.085797312f,
    0.098017140f, 0.110222207f, 0.122410675f, 0.134580709f,
    0.146730474f, 0.158858143f, 0.170961889f, 0.183039888f,
    0.195090322f, 0.207111376f, 0.219101240f, 0.231058108f,
    0.242980180f, 0.254865660f, 0.266712757f, 0.278519689f,
    0.290284677f, 0.302005949f, 0.313681740f, 0.325310292f,
    0.336889853f, 0.348418680f, 0.359895037f, 0.371317194f,
    0.382683432f, 0.393992040f, 0.405241314f, 0.416429560f,
    0.427555093f, 0.438616239f, 0.449611330f, 0.460538711f,
    0.471396737f, 0.482183772f, 0.492898192f, 0.503538384f,
    0.514102744f, 0.524589683f, 0.534997620f, 0.545324988f,
    0.555570233f, 0.565731811f, 0.575808191f, 0.585797857f,
    0.595699304f, 0.605511041f, 0.615231591f, 0.624859488f,
    0.634393284f, 0.643831543f, 0.653172843f, 0.662415778f,
    0.671558955f, 0.680600998f, 0.689540545f, 0.698376249f,
    0.707106781f, 0.715730825f, 0.724247083f, 0.732654272f,
    0.740951125f, 0.749136395f, 0.757208847f, 0.765167266f,
    0.773010453f, 0.780737229f, 0.788346428f, 0.795836905f,
    0.803207531f, 0.810457198f, 0.817584813f, 0.824589303f,
    0.831469612f, 0.838224706f, 0.844853565f, 0.851355193f,
    0.857728610f, 0.863972856f, 0.870086991f, 0.876070094f,
    0.881921264f, 0.887639620f, 0.893224301f, 0.898674466f,
    0.903989293f, 0.909167983f, 0.914209756f, 0.919113852f,
    0.923879533f, 0.928506080f, 0.932992799f, 0.937339012f,
    0.941544065f, 0.945607325f, 0.949528181f, 0.953306040f,
    0.956940336f, 0.960430519f, 0.963776066f, 0.966976471f,
    0.970031253f, 0.972939952f, 0.975702130f, 0.978317371f,
    0.980785280f, 0.983105487f, 0.985277642f, 0.987301418f,
    0.989176510f, 0.990902635f, 0.992479535f, 0.993906970f,
    0.995184727f, 0.996312612f, 0.997290457f, 0.998118113f,
    0.998795456f, 0.999322385f, 0.999698819f, 0.999924702f,
    1.000000000f,
};

/**
 * @brief 通过四分之一波查表和线性插值计算正弦、余弦
 * @param theta_e 电角度，每电周 65536 个刻度
 * @return 该角度的正弦和余弦
 */
axis_sincos_t axis_sincos(uint16_t theta_e)
{
    unsigned index = (theta_e & 0x3fffu) >> 7;                    // 象限内的查表区间 [0, 127]
    float fraction = (float)(theta_e & 0x7fu) * (1.0f / 128.0f); // 区间内的插值权重 [0, 1)

    float sin_base = sine_quarter[index];
    float cos_base = sine_quarter[SINE_INTERVALS - index];
    float sin_val = sin_base + fraction * (sine_quarter[index + 1u] - sin_base);
    float cos_val = cos_base + fraction * (sine_quarter[SINE_INTERVALS - index - 1u] - cos_base);

    switch(theta_e >> 14)
    {
        case 0:
            return (axis_sincos_t){.sin = sin_val, .cos = cos_val};

        case 1:
            return (axis_sincos_t){.sin = cos_val, .cos = -sin_val};

        case 2:
            return (axis_sincos_t){.sin = -sin_val, .cos = -cos_val};

        default:
            return (axis_sincos_t){.sin = -cos_val, .cos = sin_val};
    }
}

/**
 * @brief 将角度增量换算成整数刻度，与采样电角度相加并回绕
 * @param theta_e 采样电角度
 * @param delta_turns 有符号的角度增量，单位为电周
 * @return 补偿后的电角度
 */
uint16_t axis_advance_angle(uint16_t theta_e, float delta_turns)
{
    // 去掉整电周，再换算为角度增量刻度，65536 刻度/电周。
    float ticks = (delta_turns - (float)(int32_t)delta_turns) * 65536.0f;
    int32_t offset = (int32_t)(ticks + (ticks >= 0.0f ? 0.5f : -0.5f)); // 舍入后的整数增量刻度

    return (uint16_t)((int32_t)theta_e + offset);
}

/**
 * @brief 通过等幅 Clarke 和 Park 变换将三相电流转换到 dq 坐标系
 * @param current A、B、C 三相采样电流 (A)
 * @param trig 采样电角度的正弦和余弦
 * @return d 轴和 q 轴的实际电流 (A)
 */
axis_dq_t axis_abc_to_dq(axis_phase_current_t current, axis_sincos_t trig)
{
    // 静止 α/β 坐标系中的电流分量 (A)。
    float i_alpha = (2.0f / 3.0f) * current.ia - (1.0f / 3.0f) * (current.ib + current.ic);
    float i_beta = AXIS_INV_SQRT3_F * (current.ib - current.ic);

    return (axis_dq_t){
        .d = i_alpha * trig.cos + i_beta * trig.sin,
        .q = i_beta * trig.cos - i_alpha * trig.sin,
    };
}

/**
 * @brief dq 矢量幅值限幅，超限时等比例缩小
 * @param limit 非负有限上限，单位与 vector 一致
 */
axis_dq_t axis_limit_dq(axis_dq_t vector, float limit)
{
    float magnitude_sq = vector.d * vector.d + vector.q * vector.q;

    if(magnitude_sq > limit * limit)
    {
        float scale = limit / sqrtf(magnitude_sq);
        vector.d *= scale;
        vector.q *= scale;
    }

    return vector;
}

/**
 * @brief 通过逆 Park 和居中 SVPWM 计算三相占空比
 * @param voltage_norm 以母线电压归一化后的 dq 电压
 * @param trig 输出电角度的正弦和余弦
 * @return 三相上桥臂占空比，范围 [0, 1]
 */
axis_pwm_duty_t axis_svpwm(axis_dq_t voltage_norm, axis_sincos_t trig)
{
    // 逆 Park 得到静止 α/β 轴归一化电压；α 分量即 a 相电压。
    float va = voltage_norm.d * trig.cos - voltage_norm.q * trig.sin;
    float beta = voltage_norm.d * trig.sin + voltage_norm.q * trig.cos;

    float half_alpha = -0.5f * va;                // b/c 相共用的 α 轴电压分量
    float beta_term = 0.8660254037844386468f * beta; // b/c 相正、负叠加的 β 轴电压分量
    // 逆 Clarke 得到 b/c 相归一化相电压。
    float vb = half_alpha + beta_term;
    float vc = half_alpha - beta_term;

    // 先取 b/c 相极值，再纳入 a 相。
    float v_high = vb > vc ? vb : vc;
    float v_low = vb < vc ? vb : vc;

    if(va > v_high)
    {
        v_high = va;
    }

    if(va < v_low)
    {
        v_low = va;
    }

    // 将三相电压的最大值与最小值的中点移到 50% 占空比。
    float offset = 0.5f - 0.5f * (v_high + v_low); // 三相共用的占空比偏置
    return (axis_pwm_duty_t){
        .duty_a = axis_clamp(offset + va, 0.0f, 1.0f),
        .duty_b = axis_clamp(offset + vb, 0.0f, 1.0f),
        .duty_c = axis_clamp(offset + vc, 0.0f, 1.0f),
    };
}
