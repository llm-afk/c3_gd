#pragma once
#include "axis_encoder.h"

// C measures the output via an external gear. A/B remain rotor observations.
void axis_joint_reset(void);
void axis_joint_step(void);
bool axis_joint_zero(const axis_encoder_fb_t *reference);
