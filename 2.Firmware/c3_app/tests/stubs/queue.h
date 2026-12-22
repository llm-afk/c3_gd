#pragma once
typedef int BaseType_t;
typedef void *QueueHandle_t;
typedef struct { unsigned reserved; } StaticQueue_t;
#define pdPASS 1
#define portMAX_DELAY (~0u)
#define configASSERT(expr) do { if (!(expr)) abort(); } while (0)
#include <stdlib.h>
QueueHandle_t xQueueCreateStatic(unsigned count, unsigned size, void *store, StaticQueue_t *queue);
int xQueueReset(QueueHandle_t queue);
BaseType_t xQueueSendFromISR(QueueHandle_t queue, const void *frame, BaseType_t *woken);
int xQueueReceive(QueueHandle_t queue, void *output, unsigned timeout);
