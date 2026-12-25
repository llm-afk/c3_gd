#ifndef AXIS_ENCODER_H
#define AXIS_ENCODER_H

#include <stdbool.h>
#include <stdint.h>
#include "axis_encoder_table.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint16_t pole_pairs; // 电机极对数
    float gear_ratio;    // 减速比，电机转数 / 关节转数
    float period_s;      // axis_encoder_loop 调用周期 (s)
    float pll_bw_hz;     // 二阶 PLL 速度估计带宽，远低于采样频率
    uint16_t pri_teeth;  // 主齿轮齿数
    uint16_t sec_teeth;  // 副齿轮齿数
    bool pri_reverse;    // 主编码器方向与算法正方向相反
    bool sec_reverse;    // 副编码器方向与算法正方向相反

    // 以下零点均为方向对齐后的机械角原码。
    uint16_t pri_zero;         // 关节标零时的主编码器读数
    uint16_t sec_zero;         // 关节标零时的副编码器读数
    uint16_t electrical_zero;  // 电角度为零时的主编码器读数
    float sin2_counts, cos2_counts; // 主轴二阶误差，方向对齐后计算，零值关闭
    axis_encoder_table_t table;
} axis_encoder_cfg_t;

typedef struct {
    uint16_t a,b;             // uncorrected, last good counts
    uint32_t a_ticks,b_ticks; // DWT cycle at SPI start, wraps modulo 2^32
    uint8_t fresh, usable, secondary_fresh;    // bit 0 A, bit 1 B. Held samples never count as fresh.
} axis_pair_t;

/* 逻辑主副角，每机械圈 65536 码。主角可以由多颗器件合成。
 * 平台交付本拍原码，方向、机械零点及电角补偿统一在 Axis 处理。
 * 仅在对应 valid 为真时使用该读数。 */
typedef struct {
    uint16_t pri_raw;
    uint16_t sec_raw;
    bool pri_valid;     // 本拍主编码器帧有效
    bool sec_valid;     // 本拍副编码器帧有效
#if C3_ENCODER_LAYOUT == 2
    axis_pair_t pair;
#endif
} axis_encoder_fb_t;
#if C3_ENCODER_LAYOUT == 2
static inline bool axis_resolve_pair(axis_encoder_fb_t *fb)
{
#ifdef GD_CONSOLE
    extern bool gd_rotor_step(axis_encoder_fb_t *);
    return gd_rotor_step(fb);
#else
    (void)fb;
    return false;
#endif
}
#endif

typedef struct {
    uint16_t theta_e;       // 电角度，每电周 65536 码
    float omega_e_rad_s;    // 电角速度
    float position_rad;     // 上电按齿轮重复周期恢复，运行中连续累计
    float speed_rad_s;      // 关节角速度
} axis_encoder_output_t;

extern axis_encoder_cfg_t axis_encoder_cfg;
extern axis_encoder_fb_t axis_encoder_fb;
extern axis_encoder_output_t axis_encoder_output;

/* 填好配置和静止时的有效双编码器反馈后调用。更改方向或零点后重新初始化。
 * 齿数与减速比均须为正。改变方向后，零点须使用新方向的坐标。
 * 主副齿数比约分为 p/q 时，上电关节位置范围为 [-πq, πq) / gear_ratio。 */
void axis_encoder_init(void);
// 只更新 PLL 系数，不重建圈数、相位或速度状态。
void axis_encoder_refresh_pll(void);
// 在启动自检结束时以最新双编码器复核圈数，不改变运行中的位置和 PLL。
bool axis_encoder_position_consistent(void);
// 校准成功且已关桥后调用。保留关节原码基准，重新同步测速。
void axis_encoder_realign(bool reverse);
// 用冻结的双编码器参考帧标零。按当前帧恢复相对位置，不改变电角度零点。
bool axis_encoder_zero(const axis_encoder_fb_t *reference);

/* 每拍调用一次。上电静止时首组有效双编码器反馈自动完成初始化。
 * 之后按主编码器增量推进，相邻有效主编码器样本间的转动须小于半圈。 */
void axis_encoder_loop(void);

#ifdef __cplusplus
}
#endif

#endif
