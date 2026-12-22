#ifndef AXIS_MIT_H
#define AXIS_MIT_H

#include <math.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 所有量均以关节输出端为参考，指令和反馈采用相同的位置零点和正方向。 */
typedef struct {
    float position_rad;      // 目标位置 (rad)
    float speed_rad_s;       // 目标速度 (rad/s)
    float kp;                // 刚度 (N·m/rad)
    float kd;                // 阻尼 (N·m·s/rad)
    float torque_nm;         // 前馈力矩 (N·m)
} axis_mit_cmd_t;

static inline bool axis_mit_valid(const axis_mit_cmd_t *m)
{
    return isfinite(m->position_rad) && isfinite(m->speed_rad_s) &&
           isfinite(m->torque_nm) && m->kp >= 0 && isfinite(m->kp) &&
           m->kd >= 0 && isfinite(m->kd);
}

float axis_mit_eval(const axis_mit_cmd_t *cmd, float pos, float speed);

#ifdef __cplusplus
}
#endif

#endif
