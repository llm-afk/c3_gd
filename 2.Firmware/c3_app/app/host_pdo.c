#include "host_pdo.h"
#include "sys_control.h"
#include "sys_params.h"
#include <math.h>
#include <string.h>

static int16_t can_temperature(float t)
{
    return isfinite(t) ? (int16_t)axis_clamp(t * 10, -32767, 32767) : INT16_MIN;
}

static void parse_target(const uint8_t *data, axis_mit_cmd_t *cmd)
{
    uint16_t gains[2];
    memcpy(&cmd->position_rad, data, 4);
    memcpy(&cmd->speed_rad_s, data + 4, 4);
    memcpy(&cmd->torque_nm, data + 8, 4);
    memcpy(gains, data + 12, 4);

    cmd->kp = gains[0] * 0.01f;
    cmd->kd = gains[1] * 0.01f;
}

static void pack_motion(uint8_t *data, const sys_motion_t *fb)
{
    const float motion[] = {fb->position_rad, fb->speed_rad_s, fb->output_torque_nm};
    const int16_t temps[] = {can_temperature(fb->motor_c), can_temperature(fb->driver_c)};

    memcpy(data, motion, sizeof motion);
    memcpy(data + 12, temps, sizeof temps);
    memcpy(data + 16, &fb->errors, sizeof fb->errors);
}

bool host_pdo_exchange(com_can_frame_t *frame, uint16_t node)
{
    if (!sys_node_valid(node) || frame->can_id != can_rx_id(MSG_ID_RPDO_5, node) ||
        canfd_dlc_to_len(frame->dlc) != 16) return false;
    axis_mit_cmd_t target;
    parse_target(frame->data, &target);
    const sys_motion_t motor = sys_exchange_target(&target);
    pack_motion(frame->data, &motor);
    frame->can_id = MSG_ID_TPDO_5 + node;
    frame->dlc = canfd_len_to_dlc(20);
    return true;
}
