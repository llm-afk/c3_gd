#pragma once
#include "axis_resistance.h"

typedef struct {
    float winding_c;
    float anchor_c;
    bool valid;
} axis_winding_t;

// 单向换算。电气观测器不读取 NTC、历史温度或热模型输出。
void axis_winding_update(axis_winding_t *state, const axis_resistance_output_t *r,
                         const axis_resistance_cfg_t *cfg, float nominal, float ntc);
