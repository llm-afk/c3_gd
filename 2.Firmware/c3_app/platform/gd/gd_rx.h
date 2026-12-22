#pragma once
#include <stdatomic.h>

// Single producer (CAN0 RX ISR), single consumer (CAN task). Notifications
// are wakeups only: the monotonic counters own all eight frame slots.
typedef struct {
    com_can_frame_t frames[RX_QUEUE_DEPTH];
    atomic_uint head, tail;
    TaskHandle_t owner;
} gd_rx_t;
_Static_assert((RX_QUEUE_DEPTH & (RX_QUEUE_DEPTH-1u))==0, "power-of-two FIFO");
_Static_assert(ATOMIC_INT_LOCK_FREE==2, "ISR requires lock-free counters");

static inline bool gd_rx_push(gd_rx_t *q, const com_can_frame_t *f, BaseType_t *wake)
{
    unsigned head = atomic_load_explicit(&q->head, memory_order_relaxed);
    unsigned tail = atomic_load_explicit(&q->tail, memory_order_acquire);
    if (head-tail >= RX_QUEUE_DEPTH) return false;
    q->frames[head % RX_QUEUE_DEPTH] = *f;
    atomic_store_explicit(&q->head, head+1, memory_order_release);
    if (head==tail) xTaskNotifyFromISR(q->owner,0,eNoAction,wake);
    return true;
}
static inline bool gd_rx_pop(gd_rx_t *q, com_can_frame_t *f, TickType_t timeout)
{
    unsigned tail = atomic_load_explicit(&q->tail, memory_order_relaxed);
    if (tail==atomic_load_explicit(&q->head, memory_order_acquire)) {
        xTaskNotifyWait(0,0,NULL,timeout);
        if (tail==atomic_load_explicit(&q->head, memory_order_acquire)) return false;
    }
    *f = q->frames[tail % RX_QUEUE_DEPTH];
    atomic_store_explicit(&q->tail, tail+1, memory_order_release);
    return true;
}
// Only called by the consumer with the producer interrupt masked.
static inline void gd_rx_flush(gd_rx_t *q)
{
    atomic_store_explicit(&q->tail, atomic_load_explicit(&q->head,memory_order_relaxed),
                          memory_order_release);
}
