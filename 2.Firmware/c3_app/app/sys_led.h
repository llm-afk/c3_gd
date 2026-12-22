#ifndef SYS_LED_H
#define SYS_LED_H
#include <stdbool.h>

typedef enum {
    SYS_LED_OFF,
    SYS_LED_ON,
    SYS_LED_ERR,  /* 50 ms on, 50 ms off */
} sys_led_state_t;

typedef struct {
    void (*on)(void);
    void (*off)(void);
} sys_led_ops_t;

// Only the display falls back to one pulse. Never change the CAN address.
static inline unsigned sys_led_pulses(unsigned node)
{
    return node >= 1 && node <= 9 ? node : 1;
}

// 一轮按节点号慢闪，使能追加两次快闪。故障覆盖正常序列。
static inline unsigned sys_led_step(sys_led_state_t state, unsigned pulses, unsigned step, bool *on)
{
    *on = !(step & 1u);
    if (state == SYS_LED_ERR) return 50;
    const unsigned slow = 2u * pulses;
    const unsigned end = slow + (state == SYS_LED_ON ? 4u : 0u);
    if (step + 1 == end) return 1200;
    if (step + 1 == slow) return 450;
    return step < slow ? 180 : 65;
}

/* Defined by the platform. The LED must start off. */
extern const sys_led_ops_t sys_led_ops;

/* 任务上下文调用。新状态打断当前灯效，同一状态重复请求不重播。 */
void sys_led_request_state(sys_led_state_t state);

#ifdef C3_GD
#include <stdint.h>
void sys_led_tick(uint32_t now);
#else
void sys_led_task(void *argument);
#endif

#endif
