#ifndef AXIS_MISC_H
#define AXIS_MISC_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AXIS_TWO_PI_F      6.2831853071795864769f
#define AXIS_INV_SQRT3_F   0.5773502691896257645f

typedef struct {
    float ia;          // a 相电流 (A)
    float ib;          // b 相电流 (A)
    float ic;          // c 相电流 (A)
} axis_phase_current_t;

typedef struct {
    float duty_a;       // A 相上桥臂占空比，范围 [0, 1]
    float duty_b;       // B 相上桥臂占空比，范围 [0, 1]
    float duty_c;       // C 相上桥臂占空比，范围 [0, 1]
} axis_pwm_duty_t;

typedef struct {
    float d;
    float q;
} axis_dq_t;

typedef struct {
    float sin;
    float cos;
} axis_sincos_t;

/**
 * @brief 将数值限制在指定区间内
 * @param value 输入值
 * @param low 下限
 * @param high 上限
 * @return 限幅后的数值
 */
static inline float axis_clamp(float value, float low, float high)
{
    if(value < low)
    {
        return low;
    }

    if(value > high)
    {
        return high;
    }

    return value;
}

axis_sincos_t axis_sincos(uint16_t theta_e);
uint16_t axis_advance_angle(uint16_t theta_e, float delta_turns);

axis_dq_t axis_abc_to_dq(axis_phase_current_t current, axis_sincos_t trig);
axis_dq_t axis_limit_dq(axis_dq_t vector, float limit);
axis_pwm_duty_t axis_svpwm(axis_dq_t voltage_norm, axis_sincos_t trig);

#ifdef __cplusplus
}
#endif

#endif
