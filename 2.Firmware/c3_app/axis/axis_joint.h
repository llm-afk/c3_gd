#pragma once
#include "axis_encoder.h"

// C supplies continuous output position and zero. Calibrated A/B/pole pairs
// supply the commutation angle and output speed (PLL) for MIT/current control.
void axis_joint_reset(void);
void axis_joint_step(void);
bool axis_joint_stationary(void);
bool axis_joint_zero(const axis_encoder_fb_t *reference);
