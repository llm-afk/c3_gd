#pragma once
#include <stdint.h>
#include <stdbool.h>

enum { AXIS_TORQUE_POINTS = 16 };

typedef struct {
    float iq_a;
    float torque_nm;
} axis_torque_point_t;

typedef struct {
    uint16_t count;
    axis_torque_point_t points[AXIS_TORQUE_POINTS];
} axis_torque_cfg_t;

extern axis_torque_cfg_t axis_torque_cfg;

bool axis_torque_valid(void);
float axis_torque_from_iq(float iq_a);
float axis_torque_to_iq(float torque_nm, float limit_a);
