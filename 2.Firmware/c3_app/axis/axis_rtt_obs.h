#ifndef AXIS_RTT_OBS_H
#define AXIS_RTT_OBS_H

#include <stdint.h>

#ifdef C3_RTT_OBS

#define C3_RTT_OBS_MAGIC 0xC3A1u

enum {
    C3_RTT_OBS_VALID = 1u << 0,
    C3_RTT_OBS_MIT = 1u << 1,
    C3_RTT_OBS_PWM = 1u << 2,
};

/*
 * One complete 10 kHz current-loop observation. iq_ref_base is the
 * torque/current-limited reference before axis_voltage_iq_limit();
 * iq_ref_limited is what axis_current_loop() receives. request_v is the
 * voltage request immediately before the vector limit (including dead-time
 * compensation); applied_v is the result of axis_limit_dq(). integral_* is
 * the PI accumulator after anti-windup correction, and antiwindup_* is this
 * tick's back-calculation increment.  A request/applied difference identifies
 * vector-limit activity; the prior integral is integral - antiwindup.
 * vbus_v is the vfc-low-passed, 3-sample-median-filtered ADC used by the
 * loop; vbus_raw_v is the unfiltered 10 kHz ADC value kept in gd_bus_raw.
 */
typedef struct __attribute__((packed)) {
    uint16_t magic;
    uint8_t flags;
    uint8_t reserved;
    uint32_t count;
    uint16_t theta_e;
    float omega_e_rad_s;
    float vbus_v;
    float vbus_raw_v;
    float iq_ref_base_a;
    float iq_ref_limited_a;
    float id_measured_a;
    float iq_measured_a;
    float vd_request_v;
    float vq_request_v;
    float vd_applied_v;
    float vq_applied_v;
    float integral_d_v;
    float integral_q_v;
    float antiwindup_d_v;
    float antiwindup_q_v;
} c3_rtt_obs_record_t;

_Static_assert(sizeof(c3_rtt_obs_record_t) == 70, "C3O1 wire layout");

extern c3_rtt_obs_record_t axis_rtt_obs;
void axis_rtt_obs_init(void);
void axis_rtt_obs_emit(void);

#endif
#endif
