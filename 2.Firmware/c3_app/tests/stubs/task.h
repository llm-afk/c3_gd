#pragma once
#include "FreeRTOS.h"

void test_task_yield(void);
#define xTaskGetCurrentTaskHandle() ((TaskHandle_t)1)
#define xTaskNotify(task, value, action) ((void)(task))
#define xTaskNotifyWait(a, b, c, d) test_task_yield()
