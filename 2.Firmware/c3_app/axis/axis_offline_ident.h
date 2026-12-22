#ifndef AXIS_OFFLINE_IDENT_H
#define AXIS_OFFLINE_IDENT_H

#include "axis_misc.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float period_s;          // 调用周期 (s)
    float current_limit_a;   // 激励电流矢量幅值上限 (A)
    float excitation_hz;     // 电感辨识激励频率 (Hz)
} axis_offline_ident_cfg_t;

typedef struct {
    bool run;                // 置位并保持至结束，清零取消或返回空闲
} axis_offline_ident_cmd_t;

/* 电流和电压使用同一坐标系，电压对应本拍采样前的施加区间，速度始终取实测值。 */
typedef struct {
    axis_dq_t current_a;     // 实测电流 (A)
    axis_dq_t voltage_v;     // 施加电压估计值 (V)，已考虑限幅
    float omega_e_rad_s;     // 有符号电角速度 (rad/s)
    bool valid;              // 本组反馈有效
} axis_offline_ident_fb_t;

typedef enum {
    AXIS_OFFLINE_IDENT_IDLE,
    AXIS_OFFLINE_IDENT_RUNNING,
    AXIS_OFFLINE_IDENT_DONE,
    AXIS_OFFLINE_IDENT_FAILED,
} axis_offline_ident_state_t;

typedef enum {
    AXIS_IDENT_OK,
    AXIS_IDENT_BAD_CONFIG,
    AXIS_IDENT_BAD_FEEDBACK,
    AXIS_IDENT_MOTION,
    AXIS_IDENT_RESISTANCE,
    AXIS_IDENT_LD,
    AXIS_IDENT_LQ,
    AXIS_IDENT_NO_SPEED,
    AXIS_IDENT_FLUX,
    AXIS_IDENT_BRAKE,
} axis_offline_ident_error_t;

/* 与电流环配置的单位和峰值约定一致。 */
typedef struct {
    float resistance_ohm;    // 每相电阻 (Ω)
    float ld_h;              // d 轴电感 (H)
    float lq_h;              // q 轴电感 (H)
    float flux_wb;           // 每相永磁磁链峰值 (Wb)
} axis_offline_ident_result_t;

typedef struct {
    axis_offline_ident_state_t state;
    bool lock_angle;         // 静止测量阶段由 axis 保持任务开始时的坐标系
    axis_offline_ident_error_t error;
    // 仅 RUNNING 时由 axis 送入电流环。
    float id;                // d 轴目标电流 (A)
    float iq;                // q 轴目标电流 (A)
    axis_offline_ident_result_t result; // 仅 DONE 时有效
} axis_offline_ident_output_t;

extern axis_offline_ident_cfg_t axis_offline_ident_cfg;
extern axis_offline_ident_cmd_t axis_offline_ident_cmd;
extern axis_offline_ident_fb_t axis_offline_ident_fb;
extern axis_offline_ident_output_t axis_offline_ident_output;

/* 停机时配置并初始化，每拍更新指令和反馈后调用 loop。 */
void axis_offline_ident_init(void);
bool axis_offline_ident_valid(const axis_offline_ident_cfg_t *cfg);
bool axis_offline_ident_result_valid(const axis_offline_ident_result_t *result);
void axis_offline_ident_loop(void);

#ifdef __cplusplus
}
#endif

#endif
