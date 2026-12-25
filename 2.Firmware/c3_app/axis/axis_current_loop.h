#ifndef AXIS_CURRENT_LOOP_H
#define AXIS_CURRENT_LOOP_H

#include "axis_misc.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 调用方提供有效的 RAM 配置。带宽按 Hz 填写，时间均为秒。 */
typedef struct {
    float id_bw_hz;        // d 轴电流环带宽
    float iq_bw_hz;        // q 轴电流环带宽
    float resistance_ohm;  // 每相电阻
    float ld_h;            // d 轴电感
    float lq_h;            // q 轴电感
    float flux_wb;         // 每相永磁磁链峰值
    float period_s;        // 电流环调用周期
    float current_limit_a; // dq 轴目标电流矢量幅值上限，按相电流峰值计 (A)
    float modulation;      // SVPWM 线性区利用率 (0, 1]
    float pwm_delay_s;     // 从电流采样到输出电压生效的延迟，0 表示不补偿
#ifdef GD_CONSOLE
    float ifc; // D/Q 电流低通 (Hz)
    float vfc; // 母线电压：原始3点中值后的一阶低通 (Hz)
    float mfc; // 电机温度低通 (Hz)
    float bfc; // 驱动温度低通 (Hz)
    float dead_ns;  // Effective dead time for feedforward only, never TIMER0.
    uint8_t dead_enable; // Voltage compensation on/off.
#endif
} axis_current_cfg_t;

/* 同一采样时刻的反馈。三相电流以从逆变桥流向电机为正。 */
typedef struct {
    uint16_t theta_e;             // 65536 码对应一电周
    float omega_e_rad_s;          // 有符号电角速度
    float vbus_v;                 // 母线电压，要求大于 0
    axis_phase_current_t current; // 已去偏置的三相电流 (A)
} axis_current_fb_t;

typedef struct {
    float id;  // d 轴目标电流 (A)
    float iq;  // q 轴目标电流 (A)
} axis_current_cmd_t;

/* 配置在停机时更新，指令和反馈在每拍调用前写入。 */
extern axis_current_cfg_t axis_current_cfg;
extern axis_current_cmd_t axis_current_cmd;
extern axis_dq_t axis_current_voltage_v; // 本拍限幅后的 dq 电压指令 (V)，未扣除逆变器压降
extern axis_dq_t axis_current_measured_a; // 采样坐标系下的实测电流 (A)
extern axis_current_fb_t axis_current_fb;
extern axis_pwm_duty_t axis_current_output;  // 三相上管占空比 [0, 1]

#ifdef GD_CONSOLE
typedef struct {float hz,alpha;} axis_pole_t;
float axis_pole(axis_pole_t *state,float hz,float rate);
bool gd_phase_overcurrent(float raw_peak_a);
/* Clamp the q-axis reference so the Id=0 steady-state voltage stays inside the
 * SVPWM linear circle with regulation headroom. Preserves sign. */
float axis_voltage_iq_limit(float iq_req, float omega_e_rad_s, float vbus_v);
#endif
/* 首次使用或停机重配时调用，预计算系数并清空积分和历史误差。 */
void axis_current_loop_init(void);

/* 仅变换本拍采样，不推进 PI，不更新占空比。返回采样角的正余弦。 */
axis_sincos_t axis_current_observe(void);

/* 每个控制周期调用一次，更新三相占空比。 */
void axis_current_loop(void);

#ifdef __cplusplus
}
#endif

#endif
