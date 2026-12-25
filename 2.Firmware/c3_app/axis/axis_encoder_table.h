#ifndef AXIS_ENCODER_TABLE_H
#define AXIS_ENCODER_TABLE_H

#include <stdint.h>
#include <stdbool.h>
#include "axis_misc.h"

#ifdef GD_CONSOLE
enum { AXIS_ENCODER_POINTS = 128 };
// GD joint calibration accepts up to ~3.5 mechanical deg (35 electrical at
// 10 pole pairs). The legacy 64-point path keeps its 2 deg / 20 elec limit.
enum { AXIS_ENCODER_FIT_LIMIT_Q6 = 40960, AXIS_ENCODER_FIT_LIMIT_ELEC_Q6 = 409600 };
// A/B fused-vs-primary gap accepted by both calibration and runtime fusion.
// 1536 counts = 8.4375 mechanical degrees; previous 1456 was exceeded by 1 code.
enum { AXIS_ENCODER_FUSION_GAP_LIMIT = 1536 };
#else
enum { AXIS_ENCODER_POINTS = 64 };
enum { AXIS_ENCODER_FIT_LIMIT_Q6 = 23301, AXIS_ENCODER_FIT_LIMIT_ELEC_Q6 = 233016 };
enum { AXIS_ENCODER_FUSION_GAP_LIMIT = 1456 };
#endif

typedef struct {
    uint16_t length;  // 0 沿用二阶公式，64 启用整圈表
    uint16_t origin;  // 第一个节点对应的方向对齐机械角
    int16_t error_q6[AXIS_ENCODER_POINTS]; // 每单位为 1/64 编码器码
    // 方向对齐的主角与副原码的和、差，各自的 sin/cos 系数，随主表一起提交。
    int16_t pair_q6[4];
#ifdef GD_CONSOLE
    uint16_t b_offset;
    uint8_t reverse_b,c_reverse;
#endif
} axis_encoder_table_t;

static inline bool axis_encoder_paired(const axis_encoder_table_t *t)
{
    return t->pair_q6[0] || t->pair_q6[1] || t->pair_q6[2] || t->pair_q6[3];
}

static inline void axis_encoder_basis(uint16_t pri, uint16_t sec, float x[4])
{
    const axis_sincos_t sum = axis_sincos((uint16_t)(pri + sec));
    const axis_sincos_t diff = axis_sincos((uint16_t)(pri - sec));
    x[0] = sum.sin; x[1] = sum.cos;
    x[2] = diff.sin; x[3] = diff.cos;
}

static inline bool axis_encoder_table_valid(const axis_encoder_table_t *table, uint16_t poles)
{
    if (!table->length) return !axis_encoder_paired(table);
#ifdef GD_CONSOLE
    if (table->reverse_b>1 || table->c_reverse>1 || axis_encoder_paired(table)) return false;
#endif
    unsigned margin = 0;
    for (unsigned j = 0; j < 4; j++) {
        const int v = table->pair_q6[j];
        margin += (unsigned)(v < 0 ? -v : v);
    }
    if (margin > AXIS_ENCODER_FIT_LIMIT_ELEC_Q6 / (poles ? poles : 1u)) return false;
    if (table->length != AXIS_ENCODER_POINTS) return false;
    for (unsigned i = 0; i < AXIS_ENCODER_POINTS; i++) {
        const int v = table->error_q6[i];
#ifdef GD_CONSOLE
        if(table->error_q6[(i+1)&127]-v>=512*64)return false;
#endif
        // 与制表上限一致：GD 最大约 35 电角度（3.5 机械度）；旧路径 20 电角度。
        if (((unsigned)(v < 0 ? -v : v) + margin) * poles > AXIS_ENCODER_FIT_LIMIT_ELEC_Q6) return false;
    }
    return true;
}

static inline uint16_t axis_encoder_table_correct(const axis_encoder_table_t *table, uint16_t raw)
{
    const uint16_t u = (uint16_t)(raw - table->origin);
    enum { step=65536/AXIS_ENCODER_POINTS };
    const unsigned i = u / step;
    const int a = table->error_q6[i];
    const int b = table->error_q6[(i + 1u) & (AXIS_ENCODER_POINTS-1u)];
    const int q = a * step + (b - a) * (int)(u % step);
    return (uint16_t)(raw - q / (step*64));
}

#endif
