#include "axis.h"

// C3 + 10422 出厂初值。直接初始化各组件原有 RAM，FlashDB 按字段覆盖。
// 仅在出厂时共享极对数初值。运行时由 System 同步校准参数。
#define DEFAULT_POLE_PAIRS 16u

axis_cfg_t axis_cfg = {
#ifdef C3_GD
    .hw_overcurrent_a = 40.0f, // diagnostic threshold, not a motor rating
#else
    .hw_overcurrent_a = 130.0f,
#endif
    .mit_limit_nm = 100.0f,
    .mit_reverse = 0,
};

axis_current_cfg_t axis_current_cfg = {
#ifdef C3_GD
    .id_bw_hz = 500.0f,
    .iq_bw_hz = 500.0f,
#else
    .id_bw_hz = 400.0f,
    .iq_bw_hz = 400.0f,
#endif
    .resistance_ohm = 0.0458f,
    .ld_h = 0.0000467f,
    .lq_h = 0.0000485f,
    .flux_wb = 0.00525f,
    .period_s = AXIS_FAST_DT,
#ifdef C3_GD
    .current_limit_a = 30.0f,
#else
    .current_limit_a = 100.0f,
#endif
    .modulation = 0.9f,
    .pwm_delay_s = 0.0f,
};

axis_encoder_cfg_t axis_encoder_cfg = {
    .pole_pairs = DEFAULT_POLE_PAIRS,
    .gear_ratio = 24.0f,
    .period_s = AXIS_FAST_DT,
    .pll_bw_hz = 100.0f,
    .pri_teeth = 24u,
    .sec_teeth = 25u,
    // 正电角度下主原码递减、副原码递增。零点均用方向对齐后的读数。
    .pri_reverse = true,
    .sec_reverse = false,
    .pri_zero = 16994u,       // 主原码 48542 反向
    .sec_zero = 9955u,
    .electrical_zero = 8781u, // 主原码 56755 反向
};

axis_encoder_calib_cfg_t axis_encoder_calib_cfg = {
    .period_s = AXIS_FAST_DT,
    .pole_pairs = DEFAULT_POLE_PAIRS,
    .kind = 1,
    .align_current_a = 20.0f,
    .settle_s = 0.25f,
    .scan_rad_s = 32.0f,
    .ramp_s = 0.8f,
};

axis_offline_ident_cfg_t axis_offline_ident_cfg = {
    .period_s = AXIS_FAST_DT,
    .current_limit_a = 8.0f,
    .excitation_hz = AXIS_FAST_HZ / 20.f, // 20 samples per excitation cycle
};

// 临时线性标定，关节侧 N·m 与 q 轴峰值 A。测功机标定后可替换为非等距节点。
axis_torque_cfg_t axis_torque_cfg = {
    .count = 4,
    .points = {{0, 0}, {10, 10}, {50, 50}, {100, 100}},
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
