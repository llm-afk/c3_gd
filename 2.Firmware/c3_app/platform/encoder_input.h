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
#else
#error "Unknown C3_ENCODER_LAYOUT"
#endif

// Preserve individual raw readings even if the other sensor is missing.
static inline void encoder_input_read(axis_encoder_fb_t *last)
{
#if C3_ENCODER_LAYOUT == C3_PRIMARY_OFFAXIS_PAIR
    axis_pair_t *pair=&last->pair;
    const bool a=board_read_offaxis_a(&pair->a);
    const bool b=board_read_offaxis_b(&pair->b);
    pair->usable=(unsigned)a|((unsigned)b<<1);
    pair->fresh=pair->usable;
    last->pri_valid=false; // Axis owns conversion to mechanical angle.
#else
    last->pri_valid = board_read_primary(&last->pri_raw);
#endif
    last->sec_valid = board_read_secondary(&last->sec_raw);
}

#endif
