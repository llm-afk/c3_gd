#include "axis_mit.h"

float axis_mit_eval(const axis_mit_cmd_t *cmd, float pos, float speed)
{
    const float torque = cmd->kp * (cmd->position_rad - pos) +
                         cmd->kd * (cmd->speed_rad_s - speed) + cmd->torque_nm;
    return isfinite(torque) ? torque : NAN;
}
