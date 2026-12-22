#pragma once

#include "com_can.h"

enum { UPDATE_INDEX = 0x1F50, UPDATE_DATA_CS = 0xC3 };

// 返回 true 表示本帧可直接应答。延迟应答由 update_pdo_result 填写。
bool update_pdo_receive(com_can_frame_t *frame, bool busy);
bool update_pdo_result(com_can_frame_t *frame);
