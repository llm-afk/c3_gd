// Host-only: interrupt the real configuration check, before acceptance or rejection.
#define PDO_SIM
#include "pdo_test.c"

static const sys_field_t *watch;
static uint8_t original[4];
static uint16_t poles;
static unsigned interrupts;

bool __real_axis_torque_valid(void);
bool __wrap_axis_torque_valid(void)
{
    if (watch) {
        CHECK(!memcmp(watch->ram, original, watch->size));
        CHECK(axis_encoder_calib_cfg.pole_pairs == poles);
        watch = NULL;
        ++interrupts;
        axis_fast_loop();
        CHECK(!enabled && isfinite(axis_encoder_output.speed_rad_s));
    }
    return __real_axis_torque_valid();
}

static void edit(void *ram, const void *next, unsigned size, bool expected)
{
    const sys_field_t *field = sys_field_find(ram, size);
    const uint32_t dirty = sys_fb.dirty_groups;
    const bool calibrated = sys_fb.calibrated;
    CHECK(field && size <= sizeof original && memcmp(ram, next, size));
    memcpy(original, ram, size);
    poles = axis_encoder_calib_cfg.pole_pairs;
    // In idle the model refresh clears the loop output. Other edits must leave it alone.
    axis_current_voltage_v.d = 1.0f;
    watch = field;
    CHECK(sys_write_param(ram, next, size) == expected);
    CHECK(!watch && !memcmp(ram, expected ? next : original, size));
    CHECK(axis_encoder_cfg.pole_pairs == axis_encoder_calib_cfg.pole_pairs);
    CHECK(sys_fb.dirty_groups == (dirty | (expected ? 1u << field->group : 0u)));
    if (!expected) CHECK(sys_fb.calibrated == calibrated);
    if (calibrated && !sys_fb.calibrated) {
        // Query immediately after the SDO, before another supervisor tick.
        uint8_t bytes[20], target[16] = {0};
        const uint16_t word = test_word();
        CHECK(!(word & 1u) && (word & 8u) && (word & (1u << 11)));
        CHECK(OD_read(OD_PHASE, bytes) == CS_R_ACK_1 && bytes[0] == SYS_FAULT);
        CHECK(OD_read(0x2111, bytes) == CS_R_ACK_4 && bytes[3] == SYS_FAULT);
        CHECK(OD_read(0x2117, bytes) == CS_R_ACK_4 && bytes[0] == AXIS_FAULT_UNCALIBRATED);
        CHECK(sim_frame(0x101, target, sizeof target, bytes) == 20 && bytes[17] == 0x10);
    }
    sim_step(2);
    const bool model = field->group == PARAM_CURRENT || field->group == PARAM_RESISTANCE ||
                       ram == &axis_encoder_cfg.pole_pairs;
    CHECK(axis_current_voltage_v.d == (expected && model ? 0.0f : 1.0f));
    CHECK(axis_idle(&axis_fb) && !starts && !sys_params_status.saved);
}

#define EDIT(field, type, value, ok) edit(&(field), &(type){value}, sizeof(type), ok)

static void field_effects(void)
{
    for (size_t i = 0; i < sys_field_count; ++i) {
        const sys_field_t *f = &sys_fields[i];
        unsigned expected = SYS_FIELD_NONE;
        if (f->group == PARAM_CURRENT || f->group == PARAM_RESISTANCE) expected = SYS_FIELD_MODEL;
        if (f->group == PARAM_ENCODER) {
            if (f->ram == &axis_encoder_cfg.pole_pairs) expected = SYS_FIELD_POLES;
            else if (f->ram == &axis_encoder_cfg.pll_bw_hz) expected = SYS_FIELD_PLL;
            else if (f->ram == &axis_encoder_cfg.pri_zero || f->ram == &axis_encoder_cfg.sec_zero)
                expected = SYS_FIELD_ZERO;
            else expected = SYS_FIELD_GEOMETRY;
        }
        CHECK(f->effect == expected);
        CHECK(sys_field_invalidates_calibration(f) ==
              (expected == SYS_FIELD_GEOMETRY || expected == SYS_FIELD_POLES));
    }

    float limit = axis_current_cfg.current_limit_a;
    axis_current_voltage_v.d = 1.0f;
    CHECK(sys_write_param(&axis_current_cfg.current_limit_a, (const uint8_t *)&limit, sizeof limit));
    sim_step(2);
    CHECK(!sys_fb.dirty_groups && axis_current_voltage_v.d == 1.0f);
    EDIT(axis_encoder_cfg.pll_bw_hz, float, 120, true);
    CHECK(sys_fb.calibrated && axis_fb.position_rad == 0);
    EDIT(axis_encoder_cfg.pri_zero, uint16_t, axis_encoder_cfg.pri_zero + 100, true);
    CHECK(sys_fb.calibrated && axis_fb.position_rad < 0);
    EDIT(axis_encoder_cfg.sec_zero, uint16_t, axis_encoder_cfg.sec_zero - 2700, true);
    CHECK(sys_fb.calibrated && fabsf(axis_fb.position_rad) > .1f);
    EDIT(axis_resistance_cfg.min_step_a, float, 4, true);
    CHECK(sys_fb.calibrated);
}

int main(void)
{
    sim_init();
    field_effects();
    EDIT(axis_encoder_cfg.pole_pairs, uint16_t, 2, false);
    EDIT(axis_encoder_cfg.sin2_counts, float, 1e20f, false);
    EDIT(axis_encoder_cfg.pole_pairs, uint16_t, 20, true);
    CHECK(!sys_fb.calibrated);
    EDIT(axis_encoder_cfg.sin2_counts, float, 130, true);
    EDIT(axis_encoder_cfg.cos2_counts, float, 100, false); // combined correction too large
    EDIT(axis_encoder_cfg.pole_pairs, uint16_t, 24, false);
    EDIT(axis_current_cfg.current_limit_a, float, 19, false); // calibration needs 20 A
    EDIT(axis_current_cfg.current_limit_a, float, 25, true);
    EDIT(axis_encoder_calib_cfg.align_current_a, float, 26, false);
    EDIT(axis_offline_ident_cfg.current_limit_a, float, 26, false);
    EDIT(axis_offline_ident_cfg.current_limit_a, float, 24, true);
    EDIT(axis_current_cfg.current_limit_a, float, 23, false);
    EDIT(axis_cfg.hw_overcurrent_a, float, 25, false);
    EDIT(axis_resistance_cfg.min_step_a, float, 0, false);
    EDIT(axis_protection_cfg.motor_trip_c, float, 0, false);
    EDIT(axis_protection_cfg.driver_trip_c, float, 90, true);
    printf("PASS %u interrupted parameter checks, only validated values published\n", interrupts);
    return 0;
}
