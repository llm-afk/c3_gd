#include "sys_params.h"
#include "axis.h"
#include <math.h>
#include <string.h>

uint16_t node_id = 1;

static bool valid_calibration(const uint8_t *data) { return data[0] == 1; }
static bool valid_node(const uint8_t *data) { return sys_node_valid(data[0]); }
static bool valid_bool(const uint8_t *data) { return data[0] <= 1; }
static bool valid_float(const uint8_t *data)
{
    float value;
    memcpy(&value, data, sizeof value);
    return isfinite(value);
}

#ifdef GD_CONSOLE
// Independent bounds must reject invalid values even on the deferred write path.
static bool dead_range(const uint8_t *data,float maximum)
{
    float value;
    memcpy(&value,data,sizeof value);
    return value>=0 && value<=maximum;
}
static bool ok_ifc(const uint8_t *p){float v; memcpy(&v,p,4);return v>=500 && v<=4000;}
static bool ok_vfc(const uint8_t *p){float v; memcpy(&v,p,4);return v>=100 && v<=1000;}
static bool ok_mfc(const uint8_t *p){float v; memcpy(&v,p,4);return v>=50 && v<=400;}
static bool ok_bfc(const uint8_t *p){float v; memcpy(&v,p,4);return v>=50 && v<=400;}
static bool valid_poles(const uint8_t *data){
    uint16_t p;
    memcpy(&p,data,sizeof p);
    return gd_scan_poles_valid(p);
}
static bool valid_dead_ns(const uint8_t *data){ return dead_range(data,500.f); }
#endif

static bool old_node(const uint8_t *data)
{
    uint16_t id;
    memcpy(&id, data, sizeof id);
    return sys_node_valid(id);
}

static bool old_encoder(const uint8_t *data)
{
    return data[offsetof(axis_encoder_cfg_t, pri_reverse)] <= 1 &&
           data[offsetof(axis_encoder_cfg_t, sec_reverse)] <= 1;
}

// 只读旧版记录，按实际长度匹配。旧结构缺少的末尾字段保留编译初值。
const sys_field_t legacy_fields[] = {
    {"node_id", &node_id, sizeof node_id, PARAM_NODE_ID, SYS_FIELD_NONE, old_node},
    {"axis_encoder_cfg", &axis_encoder_cfg, offsetof(axis_encoder_cfg_t, sin2_counts), PARAM_ENCODER, SYS_FIELD_NONE, old_encoder},
    {"axis_encoder_cfg", &axis_encoder_cfg, offsetof(axis_encoder_cfg_t, table), PARAM_ENCODER, SYS_FIELD_NONE, old_encoder},
    {"axis_encoder_cfg", &axis_encoder_cfg, offsetof(axis_encoder_cfg_t, table) + offsetof(axis_encoder_table_t, pair_q6), PARAM_ENCODER, SYS_FIELD_NONE, old_encoder},
    {"et", &axis_encoder_cfg.table, offsetof(axis_encoder_table_t, pair_q6), PARAM_ENCODER, SYS_FIELD_NONE, NULL},
    {"axis_cfg", &axis_cfg, offsetof(axis_cfg_t, mit_limit_nm), PARAM_AXIS, SYS_FIELD_NONE, NULL},
#ifdef GD_CONSOLE
    {"axis_current_cfg", &axis_current_cfg, offsetof(axis_current_cfg_t, ifc), PARAM_CURRENT, SYS_FIELD_NONE, NULL},
#else
    {"axis_current_cfg", &axis_current_cfg, sizeof axis_current_cfg, PARAM_CURRENT, SYS_FIELD_NONE, NULL},
#endif
    {"axis_encoder_calib_cfg", &axis_encoder_calib_cfg, offsetof(axis_encoder_calib_cfg_t, ramp_s), PARAM_ENCODER_CALIB, SYS_FIELD_NONE, NULL},
    {"axis_encoder_calib_cfg", &axis_encoder_calib_cfg, offsetof(axis_encoder_calib_cfg_t, pair_turns), PARAM_ENCODER_CALIB, SYS_FIELD_NONE, NULL},
    {"axis_offline_ident_cfg", &axis_offline_ident_cfg, sizeof axis_offline_ident_cfg, PARAM_OFFLINE_IDENT, SYS_FIELD_NONE, NULL},
    {"axis_resistance_cfg", &axis_resistance_cfg, sizeof axis_resistance_cfg, PARAM_RESISTANCE, SYS_FIELD_NONE, NULL},
    {"axis_protection_cfg", &axis_protection_cfg, offsetof(axis_protection_cfg_t, winding_trip_c), PARAM_PROTECTION, SYS_FIELD_NONE, NULL},
};
const size_t legacy_field_count = sizeof legacy_fields / sizeof legacy_fields[0];

// 一个 RAM 参数对应一个 FlashDB 键。
const sys_field_t sys_fields[] = {
    {"id",    &node_id,                                  1, PARAM_NODE_ID,        SYS_FIELD_NONE,      valid_node},
    {"imax",  &axis_current_cfg.current_limit_a,          4, PARAM_CURRENT,        SYS_FIELD_MODEL,     valid_float},
    {"mod",   &axis_current_cfg.modulation,               4, PARAM_CURRENT,        SYS_FIELD_MODEL,     valid_float},
    {"dbw",   &axis_current_cfg.id_bw_hz,                 4, PARAM_CURRENT,        SYS_FIELD_MODEL,     valid_float},
    {"qbw",   &axis_current_cfg.iq_bw_hz,                 4, PARAM_CURRENT,        SYS_FIELD_MODEL,     valid_float},
    {"delay", &axis_current_cfg.pwm_delay_s,              4, PARAM_CURRENT,        SYS_FIELD_MODEL,     valid_float},
#ifdef GD_CONSOLE
    {"ifc", &axis_current_cfg.ifc, 4, PARAM_CURRENT, SYS_FIELD_MODEL, ok_ifc},
    {"vfc", &axis_current_cfg.vfc, 4, PARAM_CURRENT, SYS_FIELD_MODEL, ok_vfc},
    {"mfc", &axis_current_cfg.mfc, 4, PARAM_CURRENT, SYS_FIELD_MODEL, ok_mfc},
    {"bfc", &axis_current_cfg.bfc, 4, PARAM_CURRENT, SYS_FIELD_MODEL, ok_bfc},
    {"dtcomp", &axis_current_cfg.dead_ns, 4, PARAM_CURRENT, SYS_FIELD_MODEL, valid_dead_ns},
    {"dten", &axis_current_cfg.dead_enable, 1, PARAM_CURRENT, SYS_FIELD_MODEL, valid_bool},
#endif
    {"tmax",  &axis_cfg.mit_limit_nm,                    4, PARAM_AXIS,           SYS_FIELD_NONE,      valid_float},
    {"mrev",  &axis_cfg.mit_reverse,                     1, PARAM_AXIS,           SYS_FIELD_NONE,      valid_bool},
    {"hoc",   &axis_cfg.hw_overcurrent_a,                 4, PARAM_AXIS,           SYS_FIELD_NONE,      valid_float},
    {"ckind", &axis_encoder_calib_cfg.kind,               1, PARAM_ENCODER_CALIB,  SYS_FIELD_NONE,      valid_calibration},
#ifdef GD_CONSOLE
    {"abI1",
#else
    {"cali",
#endif
  &axis_encoder_calib_cfg.align_current_a,    4, PARAM_ENCODER_CALIB,  SYS_FIELD_NONE,      valid_float},
    {"ramp",  &axis_encoder_calib_cfg.ramp_s,             4, PARAM_ENCODER_CALIB,  SYS_FIELD_NONE,      valid_float},
    {"wait",  &axis_encoder_calib_cfg.settle_s,           4, PARAM_ENCODER_CALIB,  SYS_FIELD_NONE,      valid_float},
    {"pair",  &axis_encoder_calib_cfg.pair_turns,         2, PARAM_ENCODER_CALIB,  SYS_FIELD_NONE,      NULL},
    {"skip",  &axis_encoder_calib_cfg.skip_order,         2, PARAM_ENCODER_CALIB,  SYS_FIELD_NONE,      NULL},
    {"scan",  &axis_encoder_calib_cfg.scan_rad_s,         4, PARAM_ENCODER_CALIB,  SYS_FIELD_NONE,      valid_float},
    {"idi",   &axis_offline_ident_cfg.current_limit_a,    4, PARAM_OFFLINE_IDENT,  SYS_FIELD_NONE,      valid_float},
    {"idhz",  &axis_offline_ident_cfg.excitation_hz,      4, PARAM_OFFLINE_IDENT,  SYS_FIELD_NONE,      valid_float},
#ifdef GD_CONSOLE
    {"pp", &axis_encoder_cfg.pole_pairs, 2, PARAM_ENCODER, SYS_FIELD_POLES, valid_poles},
#else
    {"pp",    &axis_encoder_cfg.pole_pairs,               2, PARAM_ENCODER,        SYS_FIELD_POLES,     NULL},
#endif
    {"gear",  &axis_encoder_cfg.gear_ratio,               4, PARAM_ENCODER,        SYS_FIELD_GEOMETRY,  valid_float},
    {"pll",   &axis_encoder_cfg.pll_bw_hz,                4, PARAM_ENCODER,        SYS_FIELD_PLL,       valid_float},
#ifdef GD_CONSOLE
#define JOINT_KEY(k) "j" k
#else
#define JOINT_KEY(k) k
#endif
    {JOINT_KEY("pt"),    &axis_encoder_cfg.pri_teeth,                2, PARAM_ENCODER,        SYS_FIELD_GEOMETRY,  NULL},
    {JOINT_KEY("st"),    &axis_encoder_cfg.sec_teeth,                2, PARAM_ENCODER,        SYS_FIELD_GEOMETRY,  NULL},
    {JOINT_KEY("pr"),    &axis_encoder_cfg.pri_reverse,              1, PARAM_ENCODER,        SYS_FIELD_GEOMETRY,  valid_bool},
    {JOINT_KEY("sr"),    &axis_encoder_cfg.sec_reverse,              1, PARAM_ENCODER,        SYS_FIELD_GEOMETRY,  valid_bool},
    {JOINT_KEY("pz"),    &axis_encoder_cfg.pri_zero,                 2, PARAM_ENCODER,        SYS_FIELD_ZERO,      NULL},
    {JOINT_KEY("sz"),    &axis_encoder_cfg.sec_zero,                 2, PARAM_ENCODER,        SYS_FIELD_ZERO,      NULL},
    {JOINT_KEY("ez"),    &axis_encoder_cfg.electrical_zero,          2, PARAM_ENCODER,        SYS_FIELD_GEOMETRY,  NULL},
    {JOINT_KEY("sin2"),  &axis_encoder_cfg.sin2_counts,              4, PARAM_ENCODER,        SYS_FIELD_GEOMETRY,  valid_float},
    {JOINT_KEY("cos2"),  &axis_encoder_cfg.cos2_counts,              4, PARAM_ENCODER,        SYS_FIELD_GEOMETRY,  valid_float},
    {"rmin",  &axis_resistance_cfg.min_current_a,         4, PARAM_RESISTANCE,     SYS_FIELD_MODEL,     valid_float},
    {"rstep", &axis_resistance_cfg.min_step_a,            4, PARAM_RESISTANCE,     SYS_FIELD_MODEL,     valid_float},
    {"rref",  &axis_resistance_cfg.winding_ref_ohm,       4, PARAM_RESISTANCE,     SYS_FIELD_MODEL,     valid_float},
    {"tref",  &axis_resistance_cfg.reference_c,           4, PARAM_RESISTANCE,     SYS_FIELD_MODEL,     valid_float},
    {"rser",  &axis_resistance_cfg.series_ohm,            4, PARAM_RESISTANCE,     SYS_FIELD_MODEL,     valid_float},
    {"mt",    &axis_protection_cfg.motor_trip_c,          4, PARAM_PROTECTION,     SYS_FIELD_NONE,      valid_float},
    {"dt",    &axis_protection_cfg.driver_trip_c,         4, PARAM_PROTECTION,     SYS_FIELD_NONE,      valid_float},
    {"wtrip", &axis_protection_cfg.winding_trip_c,        4, PARAM_PROTECTION,     SYS_FIELD_NONE,      valid_float},
    {"tpct",  &axis_protection_cfg.recovery_pct,          4, PARAM_PROTECTION,     SYS_FIELD_NONE,      valid_float},
    {"uvbus", &axis_protection_cfg.vbus_low_v,            4, PARAM_PROTECTION,     SYS_FIELD_NONE,      valid_float},
    {"ovbus", &axis_protection_cfg.vbus_high_v,           4, PARAM_PROTECTION,     SYS_FIELD_NONE,      valid_float},
    {"rs",    &axis_current_cfg.resistance_ohm,           4, PARAM_CURRENT,        SYS_FIELD_MODEL,     valid_float},
    {"ld",    &axis_current_cfg.ld_h,                     4, PARAM_CURRENT,        SYS_FIELD_MODEL,     valid_float},
    {"lq",    &axis_current_cfg.lq_h,                     4, PARAM_CURRENT,        SYS_FIELD_MODEL,     valid_float},
    {"flux",  &axis_current_cfg.flux_wb,                  4, PARAM_CURRENT,        SYS_FIELD_MODEL,     valid_float},
#ifdef GD_CONSOLE
    {"jetAB",
#else
    {JOINT_KEY("et"),
#endif
    &axis_encoder_cfg.table, sizeof(axis_encoder_cfg.table), PARAM_ENCODER, SYS_FIELD_GEOMETRY, NULL},
    {"tt",    &axis_torque_cfg,        sizeof(axis_torque_cfg),        PARAM_TORQUE,  SYS_FIELD_NONE,     NULL},
};
_Static_assert(sizeof(axis_torque_cfg_t) <= sizeof(axis_encoder_cfg_t), "increase FlashDB scratch size");
const size_t sys_field_count = sizeof sys_fields / sizeof sys_fields[0];

// 同一 RAM 字段可在不同协议中使用不同索引，长度也参与匹配。
const sys_field_t *sys_field_find(const void *ram, size_t size)
{
    for (size_t i = 0; i < sys_field_count; ++i) {
        const sys_field_t *field = &sys_fields[i];
        if (field->ram == ram && field->size == size) return field;
    }
    return NULL;
}

// ADC 中断优先级高于 RTOS 临界区。绝不能先把待校验的字节写给快环再回滚。
// 仅复制待修改的组，极对数同时影响校准时长。
static bool candidate_valid(const sys_field_t *field, const uint8_t *data)
{
    if (!field || !data || (field->size != 1 && field->size != 2 && field->size != 4)) return false;
    axis_config_view_t view = axis_live_config;
    axis_encoder_calib_cfg_t calib = *view.calib;
    union {
        axis_cfg_t axis;
        axis_encoder_cfg_t encoder;
        axis_current_cfg_t current;
        axis_offline_ident_cfg_t ident;
        axis_resistance_cfg_t resistance;
        axis_protection_cfg_t protection;
    } candidate;

    // 组内偏移只由已登记的 RAM 地址决定，不使用报文提供的地址。
#define STAGE(member, copy) do { \
        const uintptr_t offset = (uintptr_t)field->ram - (uintptr_t)view.member; \
        if (offset > sizeof(copy) - field->size) return false; \
        (copy) = *view.member; \
        memcpy((uint8_t *)&(copy) + offset, data, field->size); \
        view.member = &(copy); \
    } while (0)
    switch (field->group) {
    case PARAM_NODE_ID: break; // 节点号已由字段校验器检查。
    case PARAM_AXIS: STAGE(axis, candidate.axis); break;
    case PARAM_CURRENT: STAGE(current, candidate.current); break;
    case PARAM_ENCODER:
        STAGE(encoder, candidate.encoder);
        calib.pole_pairs = view.encoder->pole_pairs;
        view.calib = &calib;
        break;
    case PARAM_ENCODER_CALIB: STAGE(calib, calib); break;
    case PARAM_OFFLINE_IDENT: STAGE(ident, candidate.ident); break;
    case PARAM_RESISTANCE: STAGE(resistance, candidate.resistance); break;
    case PARAM_PROTECTION: STAGE(protection, candidate.protection); break;
    default: return false;
    }
#undef STAGE
    return axis_config_check(&view);
}

bool sys_field_apply(const sys_field_t *field, const uint8_t *data)
{
    if (!candidate_valid(field, data)) return false;

    // 以固定宽度一次提交对齐标量，避免 ADC 中断看到逐字节更新的中间值。
    if (field->size == 4) memcpy(field->ram, data, 4);
    else if (field->size == 2) memcpy(field->ram, data, 2);
    else memcpy(field->ram, data, 1);

    switch (field->effect) {
    case SYS_FIELD_POLES:
        axis_encoder_calib_cfg.pole_pairs = axis_encoder_cfg.pole_pairs;
        axis_refresh(AXIS_REFRESH_GEOMETRY | AXIS_REFRESH_MODEL);
        break;
    case SYS_FIELD_ZERO:
    case SYS_FIELD_GEOMETRY: axis_refresh(AXIS_REFRESH_GEOMETRY); break;
    case SYS_FIELD_PLL: axis_refresh(AXIS_REFRESH_PLL); break;
    case SYS_FIELD_MODEL: axis_refresh(AXIS_REFRESH_MODEL); break;
    case SYS_FIELD_NONE: break;
    }
    return true;
}

// 未满足运行条件的标量仍可按原值存储、回读。快环只看已发布的配置。
static uint32_t values[sizeof sys_fields / sizeof sys_fields[0]];
static uint64_t pending;
_Static_assert(sizeof values / sizeof values[0] <= 64, "pending mask");

bool sys_fields_pending(void) { return pending != 0; }

const void *sys_field_value(const void *ram, size_t size)
{
    if (!pending || size > 4) return ram;
    const sys_field_t *field = sys_field_find(ram, size);
    if (!field) return ram;
    size_t i = field - sys_fields;
    return (pending & (1ull << i)) ? &values[i] : ram;
}

bool sys_field_defer(const sys_field_t *field, const uint8_t *data)
{
    if (!data || field->group == PARAM_NODE_ID || field->size > 4 ||
        (field->valid && !field->valid(data))) return false;
    uint32_t raw = 0;
    memcpy(&raw, data, field->size);
    if (!raw || (field->valid == valid_float && raw == 0x80000000u)) return false;
    size_t i = field - sys_fields;
    values[i] = raw;
    pending |= 1ull << i;
    return true;
}

// 有依赖关系的参数允许分次写入。每次循环至少消化一项才继续。
bool sys_fields_retry(const sys_field_t *replaced)
{
    if (replaced) pending &= ~(1ull << (replaced - sys_fields));
    bool invalidate = false;
    uint64_t before;
    do {
        before = pending;
        for (uint64_t bits = pending; bits; bits &= bits - 1) {
            unsigned i = __builtin_ctzll(bits);
            if (sys_field_apply(&sys_fields[i], (const uint8_t *)&values[i])) {
                pending &= ~(1ull << i);
                invalidate |= sys_field_invalidates_calibration(&sys_fields[i]);
            }
        }
    } while (pending != before);
    return invalidate;
}

void sys_fields_before_load(void)
{
    pending = 0;
    for (size_t i = 0; i < sys_field_count; ++i) {
        const sys_field_t *f = &sys_fields[i];
        if (f->size <= 4) memcpy(&values[i], f->ram, f->size);
    }
}

void sys_fields_after_load(void)
{
    if (axis_config_valid()) return;
    for (size_t i = 0; i < sys_field_count; ++i) {
        const sys_field_t *f = &sys_fields[i];
        if (f->size > 4 || f->group == PARAM_NODE_ID || !memcmp(f->ram, &values[i], f->size)) continue;
        uint32_t saved = 0;
        memcpy(&saved, f->ram, f->size);
        memcpy(f->ram, &values[i], f->size);
        values[i] = saved;
        pending |= 1ull << i;
    }
    axis_encoder_calib_cfg.pole_pairs = axis_encoder_cfg.pole_pairs;
    sys_fields_retry(NULL);
}
