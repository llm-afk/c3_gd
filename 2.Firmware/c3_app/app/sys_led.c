#include "sys_led.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdbool.h>
#include <stdint.h>

#include "com_can.h"

#ifdef C3_GD
static sys_led_state_t requested_state;

void sys_led_request_state(sys_led_state_t state)
{
    if ((unsigned)state <= SYS_LED_ERR) requested_state = state;
}

// Driven by the existing 1 kHz task. Use elapsed ticks across flash stalls.
void sys_led_tick(uint32_t now)
{
    static uint32_t deadline;
    static unsigned step;
    static bool lit, started;
    static sys_led_state_t active;
    if (!started || active != requested_state) {
        active = requested_state;
        step = 0;
        started = true;
    } else if ((int32_t)(now-deadline)<0) return;
    const unsigned pulses = sys_led_pulses(com_can_node());
    bool on;
    deadline = now + sys_led_step(active,pulses,step,&on);
    if (lit != on) {
        if (on) sys_led_ops.on();
        else sys_led_ops.off();
        lit = on;
    }
    unsigned count = active == SYS_LED_ERR ? 2 : 2*pulses + (active == SYS_LED_ON ? 4 : 0);
    if (++step >= count) step = 0;
}
#else
static TaskHandle_t sys_led_handle;
static sys_led_state_t requested_state = SYS_LED_OFF;

void sys_led_request_state(sys_led_state_t state)
{
    if ((unsigned)state > SYS_LED_ERR) return;

    taskENTER_CRITICAL();
    if (state != requested_state) {
        requested_state = state;
        if (sys_led_handle != NULL) {
            xTaskNotify(sys_led_handle, state, eSetValueWithOverwrite);
        }
    }
    taskEXIT_CRITICAL();
}

void sys_led_task(void *argument)
{
    (void)argument;
    bool output_on = false;

    /* Keep requests made before this task first runs. */
    taskENTER_CRITICAL();
    sys_led_handle = xTaskGetCurrentTaskHandle();
    sys_led_state_t state = requested_state;
    const unsigned pulses = sys_led_pulses(com_can_node());
    taskEXIT_CRITICAL();

    unsigned step = 0;
    for (;;) {
        bool on;
        const unsigned ms = sys_led_step(state, pulses, step, &on);
        if (on != output_on) {
            if (on) sys_led_ops.on();
            else sys_led_ops.off();
            output_on = on;
        }

        uint32_t next;
        if (xTaskNotifyWait(0, 0, &next, pdMS_TO_TICKS(ms)) == pdTRUE) {
            state = (sys_led_state_t)next;
            step = 0;
        } else {
            const unsigned count = state == SYS_LED_ERR ? 2 : 2 * pulses + (state == SYS_LED_ON ? 4 : 0);
            step = (step + 1) % count;
        }
    }
}
#endif
