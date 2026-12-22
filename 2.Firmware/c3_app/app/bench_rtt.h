#pragma once
// Optional lab image only. One writer on channel 1, never block the control loop.
#include "SEGGER_RTT.h"
#include "axis.h"

typedef struct {
    uint32_t magic, sequence, fast_tick, errors, pwm;
    float position, speed, torque, bus, iq_ref, iq, motor_c, driver_c;
} bench_record_t;
_Static_assert(sizeof(bench_record_t) == 52, "C3R1 wire layout");
_Static_assert(SEGGER_RTT_MAX_NUM_UP_BUFFERS > 1, "missing RTT channel");

static bool trace_ready;
static void bench_trace_init(void)
{
    static uint32_t c3_rtt_buffer[1024];
    trace_ready = SEGGER_RTT_ConfigUpBuffer(1, "C3R1", c3_rtt_buffer, sizeof c3_rtt_buffer,
                                           SEGGER_RTT_MODE_NO_BLOCK_SKIP) == 0;
}

static void bench_sample(void)
{
    static uint32_t seq;
    if (!trace_ready) return;
    const bench_record_t sample = {
        0x31523343u, ++seq, axis_fb.fast_tick, sys_error_bits(sys_errors()), axis_fb.pwm_enabled,
        axis_fb.position_rad, axis_fb.speed_rad_s, axis_fb.output_torque_nm, axis_fb.vbus_v,
        axis_fb.iq_cmd_a, axis_fb.iq_measured_a, axis_fb.motor_c, axis_fb.driver_c
    };
    SEGGER_RTT_WriteSkipNoLock(1, &sample, sizeof sample);
}
