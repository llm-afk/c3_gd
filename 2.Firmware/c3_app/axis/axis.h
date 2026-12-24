#ifndef AXIS_H
#define AXIS_H

#include "axis_timing.h"

#include "axis_current_loop.h"
#include "axis_encoder.h"
#include "axis_encoder_calib.h"
#include "axis_misc.h"
#include "axis_mit.h"
#include "axis_torque.h"
#include "axis_offline_ident.h"
#include "axis_protection.h"
#include "axis_resistance.h"
#include "axis_winding.h"
#include "axis_thermal.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float hw_overcurrent_a;  // 硬件过流保护阈值，双向相电流峰值 (A)，外设初始化时生效
    uint32_t reserved[2]; // Legacy FlashDB group layout only
    float mit_limit_nm;   // symmetric output-shaft command limit
    uint8_t mit_reverse;  // host coordinates only, independent of encoder polarity
} axis_cfg_t;

typedef enum {
    AXIS_INIT, AXIS_IDLE, AXIS_MIT,
#ifdef GD_SWEEP
    AXIS_SWEEP = 6,
#endif
    AXIS_ENCODER_CALIB = 4, AXIS_OFFLINE_IDENT, // wire value 3 retired
} axis_state_t;

typedef struct {
    axis_state_t state;
    bool zero; // one-shot, only on a new IDLE sequence
    uint32_t sequence;
    axis_mit_cmd_t mit;
} axis_cmd_t;

typedef enum {
    AXIS_TASK_NONE,
    AXIS_TASK_ENCODER_CALIB,
    AXIS_TASK_OFFLINE_IDENT,
    AXIS_TASK_ZERO,
} axis_task_t;

typedef enum {
    AXIS_TASK_IDLE,
    AXIS_TASK_RUNNING,
    AXIS_TASK_SUCCESS,
    AXIS_TASK_FAILED,
    AXIS_TASK_INTERRUPTED,
    AXIS_TASK_PENDING, // 已关桥，等待主任务确认。在线协议仍表示运行中。
} axis_task_status_t;

static inline bool axis_task_active(axis_task_status_t status)
{
    return status == AXIS_TASK_RUNNING || status == AXIS_TASK_PENDING;
}

// 与任务状态一起发布，外部不读取运行中的算法上下文。
typedef union {
    axis_encoder_fb_t zero; // 标零取请求执行拍，确认后仍使用同一对原码。
    axis_offline_ident_result_t motor;
    struct {
        uint16_t electrical_zero;
        bool pri_reverse;
        bool sec_reverse;
    } encoder;
} axis_task_result_t;

#ifdef C3_THERMAL_MODEL_HEADER
static inline float axis_mean_i2(uint64_t sum, uint32_t ticks)
{
    return ticks ? (float)sum / (16384.0f * (float)ticks) : 0;
}

#endif
// 主任务汇总的对外反馈。快环只发布同拍采样和自身状态。
typedef struct {
    uint32_t sequence, fast_tick, task_sequence;
#ifdef C3_THERMAL_MODEL_HEADER
    uint64_t i2_sum_q14;      // 20 kHz 累计值，按采样计数差求平均
#endif
    axis_state_t state;                  // 实际运行状态
    axis_fault_t fault;                  // 系统故障原因，任务失败单独反馈
    axis_task_t task;                    // 当前或最近一次受理的任务
    axis_task_status_t task_status;       // 结束后保留至下一任务受理，结果见对应算法输出
    float motor_c;                       // 电机温度 (°C)
    float driver_c;                      // 驱动器温度 (°C)
    axis_phase_current_t current_offset; // 本次上电测得的三相零偏 (A)
    float kt_nm_a;                       // 关节端参考力矩常数 (N·m/A)，q 轴峰值电流
    float position_rad;
    float speed_rad_s;
    float vbus_v;
    float iq_cmd_a;                      // 电流环实际收到的指令
    float peak_current_a;                // 本次或最近一次运行的最大绝对相电流
    bool pwm_enabled;                    // 实测主输出状态
    uint32_t fault_latched;              // 本轮所有锁存故障，fault 为首次停机原因
    uint32_t fault_active;               // 仍阻止清故障的条件
    axis_resistance_output_t resistance;
    axis_winding_t winding;
#ifdef C3_THERMAL_MODEL_HEADER
    axis_thermal_prediction_t prediction; // 旁路 RAM，仅供记录
#endif
    axis_protection_output_t protection;
    float iq_measured_a;
    float output_torque_nm;
    axis_encoder_fb_t encoder;          // 与位置反馈同一拍的原码及有效标志

    uint8_t task_error;
    axis_task_result_t result;
} axis_fb_t;

// 空闲且无锁存错误，实际功率桥状态由调用方另行确认。
static inline bool axis_idle(const axis_fb_t *fb)
{
    return fb->state == AXIS_IDLE && !fb->fault_latched;
}

extern axis_cfg_t axis_cfg;
extern axis_fb_t axis_fb;

// SWD diagnostics, A/B/C in amperes. Read only after self-check.
typedef struct {
    axis_phase_current_t mean_a, std_a;
    uint32_t samples;
} axis_offset_stats_t;
extern volatile axis_offset_stats_t axis_offset_stats;   // 主任务在慢环后读取

typedef struct {
    void (*read_enc)(axis_encoder_fb_t *fb);
    void (*read_current)(axis_phase_current_t *current); // 三相电流 (A)，未扣除实测零偏
    float (*read_vbus)(void);        // 母线电压 (V)
    float (*read_motor_temp)(void);  // 电机温度 (°C)
    float (*read_driver_temp)(void); // 驱动器温度 (°C)
    bool (*read_pwm_state)(void);  // 读取三相主输出实际使能状态
    void (*set_pwm_state)(bool enable);  // 开关主输出，不停采样
    void (*set_pwm)(const axis_pwm_duty_t *duty);  // 写下一拍的三相占空比
    axis_fault_t (*read_pwm_trip)(void); // 平台锁存的停机原因，软件清故障不能复位硬件
} axis_ops_t;

extern const axis_ops_t axis_ops;

/* ADC DMA 完成中断调用，20 kHz。 */
void axis_fast_control(void);
void axis_fast_feedback(void);
static inline void axis_fast_loop(void)
{
    axis_fast_control();
    axis_fast_feedback();
}

// 主任务每拍先取反馈，再且只发布一次。确认仅适用于本拍同序号的待提交结果。
bool axis_collect(void);
void axis_publish(const axis_cmd_t *cmd, bool accept_result);

// 校验只读视图，标量候选和运行配置使用同一套跨字段约束。
typedef struct {
    const axis_cfg_t *axis;
    const axis_current_cfg_t *current;
    const axis_encoder_cfg_t *encoder;
    const axis_encoder_calib_cfg_t *calib;
    const axis_offline_ident_cfg_t *ident;
    const axis_resistance_cfg_t *resistance;
    const axis_protection_cfg_t *protection;
} axis_config_view_t;
extern const axis_config_view_t axis_live_config;
bool axis_config_check(const axis_config_view_t *view);
bool axis_config_valid(void);
// 失能时由主任务通知，快环在关桥期间更新模型缓存。
enum { AXIS_REFRESH_PLL = 1, AXIS_REFRESH_GEOMETRY = 2, AXIS_REFRESH_MODEL = 4 };
void axis_refresh(unsigned mask);

#ifdef __cplusplus
}
#endif

#endif
