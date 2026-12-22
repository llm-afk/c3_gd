#pragma once
#include <stdbool.h>

// 监督学习模型只旁路预测，不参与 PWM、清错或过温保护。
typedef struct {
    float heat_per_a2, cooling_per_s;
} axis_thermal_weights_t;

typedef struct {
    float celsius, remainder, seconds_without_rs;
    bool valid;
} axis_thermal_prediction_t;

extern const axis_thermal_weights_t axis_thermal_weights;

void axis_thermal_predict(axis_thermal_prediction_t *state, const axis_thermal_weights_t *weights,
                          float dt, float current_sq, float motor_c, float measured_c);
