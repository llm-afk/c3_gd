#ifndef AXIS_ENCODER_CALIB_H
#define AXIS_ENCODER_CALIB_H

#include <stdbool.h>
#include <stdint.h>
#include "axis_encoder_table.h"
#include "axis_encoder.h"
#ifdef GD_CONSOLE
// Fixed 600 rpm mechanical scan, 10 kHz control. Reserve >=20 ticks/electrical turn.
enum { GD_SCAN_RPS = 10, GD_SCAN_MIN_POLES = 3, GD_SCAN_MAX_POLES = 10000/(20*GD_SCAN_RPS) };
static inline bool gd_scan_poles_valid(uint16_t p){
    return p>=GD_SCAN_MIN_POLES && p<=GD_SCAN_MAX_POLES;
}
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float period_s;          // 调用周期 (s)
    uint16_t pole_pairs;     // 电机极对数
    float align_current_a;   // 对齐和扫角用的 d 轴电流 (A)
    float settle_s;          // 对齐后等待稳定的时间 (s)
    float scan_rad_s;        // 扫描电角速度幅值 (rad/s)
    float ramp_s;            // 对齐电流从零平滑升到设定值的时间 (s)
    uint16_t pair_turns;     // 0 单圈主轴校准；3～8 双角拟合，单向机械圈数
    uint16_t skip_order;     // 主表不写入的机械阶次，0 保留全部，3～16 排除指定阶
    uint8_t kind;            // 1 = dual magnetic geared encoders
} axis_encoder_calib_cfg_t;

typedef struct {
    bool run;                // 置位并保持至结束，清零取消或返回空闲
} axis_encoder_calib_cmd_t;

/* 未做方向和零点修正的机械角，每圈 65536 码。 */
typedef struct {
    uint16_t pri_raw;
    bool pri_valid;
    uint16_t sec_raw;
    bool sec_valid;
#if C3_ENCODER_LAYOUT == 2
    axis_pair_t pair;
#endif
} axis_encoder_calib_fb_t;

typedef enum {
    AXIS_ENCODER_CALIB_IDLE,
    AXIS_ENCODER_CALIB_RUNNING,
    AXIS_ENCODER_CALIB_DONE,
    AXIS_ENCODER_CALIB_FAILED,
} axis_encoder_calib_state_t;

typedef enum {
    AXIS_CALIB_OK,
    AXIS_CALIB_BAD_CONFIG,
    AXIS_CALIB_BAD_FRAME,
    AXIS_CALIB_TRAVEL_ERROR,
    AXIS_CALIB_RETURN_ERROR,
    AXIS_CALIB_FIT_ERROR,
} axis_encoder_calib_error_t;

typedef struct {
    bool pri_reverse;         // 主编码器原码是否需反向
    uint16_t electrical_zero; // 电角度为零时，方向对齐并补偿后的主编码器机械角
    float sin2_counts, cos2_counts; // 方向对齐后机械角的二阶误差，单位为码
    axis_encoder_table_t table;
} axis_encoder_calib_result_t;

typedef struct {
    axis_encoder_calib_state_t state;
    axis_encoder_calib_error_t error;
    // 仅 RUNNING 时由 axis 送入电流环，使用给定的旋转坐标系。
    uint16_t theta_e;        // 给定电角度，每电周 65536 码
    float omega_e_rad_s;     // 给定电角速度 (rad/s)
    float id;                // d 轴目标电流 (A)
    float iq;                // q 轴目标电流 (A)
    axis_encoder_calib_result_t result; // 仅 DONE 时有效，不含关节标零
} axis_encoder_calib_output_t;

extern axis_encoder_calib_cfg_t axis_encoder_calib_cfg;
extern axis_encoder_calib_cmd_t axis_encoder_calib_cmd;
extern axis_encoder_calib_fb_t axis_encoder_calib_fb;
extern axis_encoder_calib_output_t axis_encoder_calib_output;

/* 停机时配置并初始化，每拍更新指令和反馈后调用 loop。 */
void axis_encoder_calib_init(void);
bool axis_encoder_calib_valid(const axis_encoder_calib_cfg_t *cfg);
unsigned axis_encoder_calib_duration_ms(const axis_encoder_calib_cfg_t *cfg);
unsigned axis_encoder_calib_timeout_ms(void);
void axis_encoder_calib_loop(void);

#ifdef __cplusplus
}
#endif

#endif
