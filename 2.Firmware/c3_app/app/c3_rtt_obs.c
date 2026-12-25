#include "axis_rtt_obs.h"

#ifdef C3_RTT_OBS

#include "SEGGER_RTT.h"
#include "axis.h"

c3_rtt_obs_record_t axis_rtt_obs;
volatile uint32_t c3_obs_gate;
volatile uint32_t c3_obs_count;
volatile uint32_t c3_obs_drops;
static uint32_t c3_obs_buffer[1024];
static bool c3_obs_ready;

void axis_rtt_obs_init(void)
{
    c3_obs_ready = SEGGER_RTT_ConfigUpBuffer(1, "C3O1", c3_obs_buffer,
                                             sizeof c3_obs_buffer,
                                             SEGGER_RTT_MODE_NO_BLOCK_SKIP) == 0;
}

void axis_rtt_obs_emit(void)
{
    if (!c3_obs_gate || !c3_obs_ready) return;
    c3_rtt_obs_record_t r = axis_rtt_obs;
    r.magic = C3_RTT_OBS_MAGIC;
    r.count = ++c3_obs_count;
    r.reserved = 0;
    if (axis_fb.state == AXIS_MIT) r.flags |= C3_RTT_OBS_MIT;
    if (axis_fb.pwm_enabled) r.flags |= C3_RTT_OBS_PWM;
    if (!SEGGER_RTT_WriteSkipNoLock(1, &r, sizeof r)) ++c3_obs_drops;
}

#endif
