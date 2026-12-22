#pragma once
#include <stddef.h>
typedef void *TaskHandle_t;
typedef unsigned TickType_t;
#define pdMS_TO_TICKS(ms) (ms)
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
