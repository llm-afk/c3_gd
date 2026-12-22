#include "axis_thermal.h"
#include <math.h>

// 仅显式指定已审核的模型头文件时编译权重。默认未训练。
#ifdef C3_THERMAL_MODEL_HEADER
#include C3_THERMAL_MODEL_HEADER
#else
const axis_thermal_weights_t axis_thermal_weights = {0};
#endif

void axis_thermal_predict(axis_thermal_prediction_t *s, const axis_thermal_weights_t *m,
                          float dt, float current_sq, float motor_c, float measured_c)
{
    if (!(m->heat_per_a2 > 0 && m->cooling_per_s > 0 && dt > 0 && dt <= 0.2f &&
          dt * m->cooling_per_s < 1 && current_sq >= 0 &&
          isfinite(current_sq + motor_c + m->heat_per_a2))) {
        s->valid = false;
        return;
    }
    if (!s->valid) {
        *s = (axis_thermal_prediction_t){.celsius=motor_c, .seconds_without_rs=INFINITY};
    }
    const float heat = m->heat_per_a2 * current_sq * (234.5f + s->celsius) / 259.5f;
    float change = dt * (heat + m->cooling_per_s * (motor_c - s->celsius));
    // 只在新鲜绝对测量到达时融合一次，不能把保持的旧测量当成连续真值。
    if (isfinite(measured_c)) {
        change += 0.1f * (measured_c - s->celsius);
        s->seconds_without_rs = 0;
    } else {
        s->seconds_without_rs += dt;
    }
    // 1 ms 步长时保留小于浮点分辨率的温升。
    const float delta = change + s->remainder;
    const float next = s->celsius + delta;
    s->remainder = delta - (next - s->celsius);
    s->celsius = next;
    s->valid = isfinite(next) && next > -234.5f;
}
