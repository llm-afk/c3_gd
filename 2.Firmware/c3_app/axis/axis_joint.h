#pragma once
#include "axis_encoder.h"

// C anchors startup and zero. Calibrated A/B track subsequent displacement.
void axis_joint_reset(void);
void axis_joint_step(void);
bool axis_joint_stationary(void);
bool axis_joint_zero(const axis_encoder_fb_t *reference);
