#include "axis.h"
#include "axis_current_limits.h"

// C3 + 10422 出厂初值。直接初始化各组件原有 RAM，FlashDB 按字段覆盖。
// 仅在出厂时共享极对数初值。运行时由 System 同步校准参数。
#ifdef GD_A2_RUN
// C1 Firmware_app/Source/od.c BRANCH_A2_XINZHI reference only.
#define DEFAULT_POLE_PAIRS 10u
#else
#define DEFAULT_POLE_PAIRS 16u
#endif

axis_cfg_t axis_cfg = {
#ifdef C3_GD
    .hw_overcurrent_a = GD_WATCHDOG_MAX_A, // ADC threshold, not a motor rating
#else
    .hw_overcurrent_a = 130.0f,
#endif
    .mit_limit_nm = 100.0f,
    .mit_reverse = 0,
};

axis_current_cfg_t axis_current_cfg = {
#ifdef C3_GD
#if defined(GD_CONSOLE) && !defined(GD_SCOPE_200)
    .id_bw_hz = 400.0f,
    .iq_bw_hz = 400.0f,
#elif defined(GD_SCOPE_200)
    .id_bw_hz = 200.0f,
    .iq_bw_hz = 200.0f,
#else
    .id_bw_hz = 500.0f,
    .iq_bw_hz = 500.0f,
#endif
#else
    .id_bw_hz = 400.0f,
    .iq_bw_hz = 400.0f,
#endif
#ifdef GD_FIT
    // Fixed stator-frame low-current estimate. No measured flux or rotor zero.
    .resistance_ohm = .12054f,
    .ld_h = 137.17e-6f,
    .lq_h = 147.19e-6f,
#elif defined(GD_A2_RUN)
    .resistance_ohm = 0.110f,
    .ld_h = 135e-6f,
    .lq_h = 135e-6f,
#else
    .resistance_ohm = 0.0458f,
    .ld_h = 0.0000467f,
    .lq_h = 0.0000485f,
#endif
    .flux_wb = 0.00525f,
    .period_s = AXIS_FAST_DT,
    .current_limit_a = 100.0f,
    .modulation = 0.9f,
#ifdef GD_CONSOLE
    // Compensate the sample -> compute -> preload -> latch delay in inverse Park.
    // 100 us inverse-Park delay compensation. The 100..200 us sweep showed
    // 175 us slightly lower ripple, but 100 us is the selected production default.
    .pwm_delay_s = 0.0001f,
#else
    .pwm_delay_s = 0.0f,
#endif
#ifdef GD_CONSOLE
    .ifc = 2000.f,
    .vfc = 100.f,
    .mfc = 100.f,
    .bfc = 100.f,
    .dead_ns = 200.f, // Default compensation time in ns.
    .dead_enable = 1,
#endif
};

axis_encoder_cfg_t axis_encoder_cfg = {
    .pole_pairs = DEFAULT_POLE_PAIRS,
#ifdef GD_CONSOLE
    .gear_ratio = 5.5f * 5.5f,
#else
    .gear_ratio = 24.0f,
#endif
    .period_s = AXIS_FAST_DT,
    .pll_bw_hz = 100.0f,
#ifdef GD_CONSOLE
    // Output drive gear / C magnet gear. Not rotor reduction.
    .pri_teeth = 30u, .sec_teeth = 23u, .sec_reverse = true,
#else
    .pri_teeth = 24u,
    .sec_teeth = 25u,
    // 正电角度下主原码递减、副原码递增。零点均用方向对齐后的读数。
    .pri_reverse = true,
    .sec_reverse = false,
    .pri_zero = 16994u,       // 主原码 48542 反向
    .sec_zero = 9955u,
    .electrical_zero = 8781u, // 主原码 56755 反向
#endif
};

axis_encoder_calib_cfg_t axis_encoder_calib_cfg = {
    .period_s = AXIS_FAST_DT,
    .pole_pairs = DEFAULT_POLE_PAIRS,
    .kind = 1,
#ifdef GD_CONSOLE
    .align_current_a = 10.0f,
#else
    .align_current_a = 20.0f,
#endif
    .settle_s = 0.25f,
    .scan_rad_s = 32.0f,
    .ramp_s = 0.8f,
};

axis_offline_ident_cfg_t axis_offline_ident_cfg = {
    .period_s = AXIS_FAST_DT,
    .current_limit_a = 8.0f,
    .excitation_hz = AXIS_FAST_HZ / 20.f, // 20 samples per excitation cycle
};

// Joint torque (N.m) vs peak Iq (A). FlashDB "tt" overrides these defaults.
axis_torque_cfg_t axis_torque_cfg = {
    .count = 4,
#ifdef GD_CONSOLE
    // FLP6 mean 5.4385 mWb, 10 pole pairs, ratio 30.25, eta=1.
    // Kt = 2.467719375 N.m/A. Fixed estimates, not dyno measurements.
    .points = {{0, 0}, {10, 24.677194f}, {50, 123.385969f}, {100, 246.771938f}},
#else
    .points = {{0, 0}, {10, 10}, {50, 50}, {100, 100}},
#endif
};

axis_resistance_cfg_t axis_resistance_cfg = {
    .min_current_a = 3.0f,
    .min_step_a = 3.0f,
};

axis_protection_cfg_t axis_protection_cfg = {
    .motor_trip_c = 150.0f,
    .driver_trip_c = 100.0f,
    .winding_trip_c = 150.0f,
    .recovery_pct = 70.0f,
    .vbus_low_v = 20.0f, .vbus_high_v = 70.0f,
};
