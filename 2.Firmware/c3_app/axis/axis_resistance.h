#ifndef AXIS_RESISTANCE_H
#define AXIS_RESISTANCE_H

#include "axis_misc.h"
#include <stdbool.h>
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float min_current_a;      // 同极性平台的最小 |Iq| (A)
    float min_step_a;         // 平台间的最小 |ΔIq| (A)
    float winding_ref_ohm;    // 已知温度下的绕组相电阻 (Ω)，0 表示使用 RAM Rs 及 25 °C
    float reference_c;        // 参考绕组温度 (°C)
    float series_ohm;         // 参考工况下单相串联电阻 (Ω)
} axis_resistance_cfg_t;

typedef struct {
    float period_s;           // 观测采样周期 (s)
    float nominal_ohm;        // RAM Rs，未单独标定时作为 25 °C 基准
    float ld_h;
    float lq_h;
    float flux_wb;
    uint16_t pole_pairs;
} axis_resistance_motor_t;

typedef struct {
    unsigned ticks;
    float iq, vq_compensated, speed, travel, delta_iq;
} axis_rs_interval_t;

static inline void axis_resistance_accumulate(axis_rs_interval_t *x, float previous, float iq,
                                              float vq, float speed, float flux_d)
{
    ++x->ticks;
    x->iq += (iq + previous) * 0.5f;
    x->delta_iq += iq - previous;
    x->speed += speed;
    x->travel += fabsf(speed);
    x->vq_compensated += vq - speed * flux_d;
}

typedef struct {
    bool observe;             // MIT 且反馈有效，其他状态仅更新时效
    float iq_ref_a;
    axis_dq_t current_a;
    float voltage_q_v;        // 与电流增量对应的已施加 q 轴电压估计
    float omega_e_rad_s;
    // 相邻慢环快照之间的快环积分，瞬时反馈仍供任务与 PDO 使用。
    axis_rs_interval_t interval;
} axis_resistance_fb_t;

typedef struct {
    float effective_ohm;      // 含串联电阻的相电阻估计
    float raw_ohm;            // 最新电气估计，未限速
    float delta_ohm;          // 相对本次恒流起点的变化量
    float age_s;
    uint32_t accepted;        // 通过筛选的候选个数
    bool valid;               // 5 个差分候选或 3 个恒流窗口，5 s 无更新失效
    bool updated;             // 仅产生新观测的这一拍
    bool new_hold;            // 恒流平台重新锚定
    bool relative;            // 恒流段相对温升，非独立绝对测阻
} axis_resistance_output_t;

extern axis_resistance_cfg_t axis_resistance_cfg;
extern axis_resistance_fb_t axis_resistance_fb;
extern axis_resistance_output_t axis_resistance_output;

void axis_resistance_init(const axis_resistance_motor_t *motor);
void axis_resistance_loop(void);

#ifdef __cplusplus
}
#endif
#endif
