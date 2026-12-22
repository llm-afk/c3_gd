#ifndef C3_ENCODER_INPUT_H
#define C3_ENCODER_INPUT_H

#include "axis_encoder.h"

// 仅由实现 read_enc 的板级文件包含。硬件结构在编译期确定，与校准种类无关。
#define C3_PRIMARY_SINGLE 1
#define C3_PRIMARY_OFFAXIS_PAIR 2
#ifndef C3_ENCODER_LAYOUT
#define C3_ENCODER_LAYOUT C3_PRIMARY_SINGLE
#endif

// 各读函数消费本拍已完成的帧，不阻塞。返回 false 时不得写入输出。
static bool board_read_secondary(uint16_t *raw);
#if C3_ENCODER_LAYOUT == C3_PRIMARY_SINGLE
static bool board_read_primary(uint16_t *raw);
#elif C3_ENCODER_LAYOUT == C3_PRIMARY_OFFAXIS_PAIR
static bool board_read_offaxis_a(uint16_t *raw);
static bool board_read_offaxis_b(uint16_t *raw);
static bool board_fuse_primary(uint16_t a, uint16_t b, uint16_t *primary);

static inline bool board_read_primary(uint16_t *raw)
{
    uint16_t a, b;
    const bool valid_a = board_read_offaxis_a(&a);
    const bool valid_b = board_read_offaxis_b(&b);
    uint16_t fused;
    if (!valid_a || !valid_b || !board_fuse_primary(a, b, &fused)) return false;
    *raw = fused;
    return true;
}
#else
#error "Unknown C3_ENCODER_LAYOUT"
#endif

// 同一接口始终只有两个逻辑角。无效时保留最后一次有效原码，供诊断。
static inline void encoder_input_read(axis_encoder_fb_t *last)
{
    last->pri_valid = board_read_primary(&last->pri_raw);
    last->sec_valid = board_read_secondary(&last->sec_raw);
}

#endif
