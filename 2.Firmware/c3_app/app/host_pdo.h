#pragma once
#include "com_can.h"

bool host_pdo_exchange(com_can_frame_t *frame, uint16_t node);
