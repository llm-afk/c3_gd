#include "update_pdo.h"
#include "sys_update.h"
#include <string.h>

static void reply(com_can_frame_t *frame, uint8_t cs, uint32_t value)
{
    frame->dlc = 8;
    frame->data[0] = cs;
    memcpy(frame->data + 4, &value, 4);
}

bool update_pdo_receive(com_can_frame_t *frame, bool busy)
{
    // MC uses the request ID for ACKs. In stream mode all 8 bytes are
    // opaque payload, even when they happen to resemble a C3 header.
    if (frame->dlc == 4 || (frame->dlc == 8 && sys_update_mc_active())) {
        uint32_t marker;
        memcpy(&marker, frame->data, 4);
        unsigned command = frame->dlc == 8 ? UPDATE_BLOCK :
                           marker == 0xddddddddu ? UPDATE_BEGIN :
                           marker == UINT32_MAX ? UPDATE_COMMIT : 0;
        frame->can_id = MSG_ID_IAP_REQ + (frame->can_id & CAN_NODE_MASK);
        if (!busy && command && sys_update_mc_submit(command, frame->data)) return false;
        frame->dlc = 4;
        memset(frame->data, 0, 4);
        return true;
    }
    // The transfer tag is private to the IAP PDO. Never route it through the OD.
    if ((frame->dlc != 8 && frame->dlc != 15) ||
        (frame->data[1] | (frame->data[2] << 8)) != UPDATE_INDEX) {
        memset(frame->data, 0, 8);
        reply(frame, CS_ERR, 0);
        return true;
    }
    const uint8_t cmd = frame->data[3];
    const uint8_t cs = frame->data[0];
    uint32_t value;
    memcpy(&value, frame->data + 4, 4);

    if (cmd <= 2 && cs == CS_R && frame->dlc == 8 && !value && update_port.supported()) {
        const uint32_t info = cmd == 0 ? sys_update_state() :
                              cmd == 1 ? update_port.image_length() : update_port.image_crc();
        reply(frame, CS_R_ACK_4, info);
        return true;
    }

    const bool block = cmd == UPDATE_BLOCK && frame->dlc == 15 && cs == UPDATE_DATA_CS;
    const bool control = (cmd == UPDATE_BEGIN || cmd == UPDATE_COMMIT) && frame->dlc == 8 && cs == CS_W_4;
    const bool abort = cmd == UPDATE_ABORT && frame->dlc == 8 && cs == CS_W_1;
    if (!busy && (block || control || abort) &&
        sys_update_submit(cmd, value, block ? frame->data + 8 : NULL)) return false;

    reply(frame, CS_ERR, 0);
    return true;
}

bool update_pdo_result(com_can_frame_t *frame)
{
    uint32_t received;
    bool ok;
    if (!sys_update_result(&ok, &received)) return false;
    if (get_msg_id(frame->can_id) == MSG_ID_IAP_REQ) {
        if (!ok) {
            frame->dlc = 4;
            memset(frame->data, 0, 4);
        } else if (frame->dlc == 8) frame->dlc = 0;
    } else {
        reply(frame, ok ? CS_W_ACK : CS_ERR, received);
    }
    return true;
}
