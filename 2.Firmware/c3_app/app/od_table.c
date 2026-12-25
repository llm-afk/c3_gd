#include "od.h"
#include "FreeRTOS.h"
#include "task.h"
#include "sys_control.h"
#include "sys_params.h"
#include <string.h>

static uint16_t host_status_word(const sys_status_t *s, const axis_fb_t *motor)
{
    const sys_errors_t errors = sys_errors();
    uint16_t word = 0;

    if (s->phase == SYS_READY) word |= 1u << 0;
    if (motor->pwm_enabled) word |= 1u << 1;
    if (motor->state == AXIS_MIT) word |= 1u << 2;
    if (errors.latched) word |= 1u << 3;
    // bit 4 reserved. Saving is an operation result, not a drive fault.
    if (motor->state == AXIS_ENCODER_CALIB) word |= 1u << 5;
    if (motor->state == AXIS_OFFLINE_IDENT) word |= 1u << 6;
    if (s->phase == SYS_SERVICE) word |= 1u << 7;

    if (s->op[OP_CALIB] == OP_SUCCESS) word |= 1u << 8;
    if (s->op[OP_IDENT] == OP_SUCCESS) word |= 1u << 9;
    if (sys_encoder_dirty()) word |= 1u << 10;
    if (errors.active) word |= 1u << 11;
    if (motor->fault_latched & AXIS_RESET_REQUIRED_MASK) word |= 1u << 12;
    if (motor->state == AXIS_MIT || axis_task_active(motor->task_status)) word |= 1u << 13;
    if (s->updating) word |= 1u << 15;
    return word;
}

// MC 控制字低字节为一次性命令，消费后清零。读回值不代表 MOS 状态。
static uint16_t control_word;
// Legacy MC discovery only. C3 diagnostics always use sys_errors().
static uint16_t mc_error_placeholder;

static bool control(uint8_t *data)
{
    // MC low-byte opcodes, including 0x03 (home). Not a bit mask.
    if (!sys_request((sys_action_t)data[0])) return false;
    control_word = (uint16_t)data[1] << 8;
    return true;
}

static bool save(uint8_t *data) { return data[0] == 1 && sys_save_request(); }


static bool status(uint8_t *data)
{
    const uint16_t word = host_status_word(&sys_fb, &axis_fb);
    memcpy(data, &word, sizeof word);
    return true;
}

static bool state(uint8_t *data)
{
    data[0] = axis_fb.state;
    data[1] = axis_fb.task;
    data[2] = axis_fb.task_status == AXIS_TASK_PENDING ? AXIS_TASK_RUNNING : axis_fb.task_status;
    data[3] = axis_fb.pwm_enabled;
    return true;
}

static bool action(uint8_t *data)
{
    data[0] = sys_fb.action;
    data[1] = sys_fb.result;
    data[2] = axis_fb.task_error;
    data[3] = sys_fb.phase;
    return true;
}

// 结果联合体只属于最近一次同类且已经生效的动作，候选值不对外可见。
static bool word(uint8_t *data, uint32_t value)
{
    memcpy(data, &value, 4);
    return true;
}

#ifdef GD_CONSOLE
static bool joint_status(uint8_t *d) {
    const axis_encoder_fb_t *e=&axis_fb.encoder;
    return word(d,(e->pair.fresh&3u) | (e->pair.secondary_fresh?4u:0u) |
        (e->sec_valid?8u:0u) | (e->pri_valid?16u:0u));
}
static bool joint_ab(uint8_t *d) {
    return word(d,axis_fb.encoder.pair.a | ((uint32_t)axis_fb.encoder.pair.b<<16));
}
static bool joint_c(uint8_t *d) { return word(d,axis_fb.encoder.sec_raw); }
#endif
static bool receipt_read(uint8_t *d) { return word(d, sys_action_receipt()); }
static bool fault(uint8_t *d) { return word(d, sys_errors().primary); }
static bool active(uint8_t *d) { return word(d, sys_errors().active); }
static bool latched(uint8_t *d) { return word(d, sys_errors().latched); }
static bool loaded(uint8_t *d) { return word(d, sys_params_status.loaded); }
static bool failed(uint8_t *d) { return word(d, sys_params_status.failed); }

// C3 状态 PDO v1 与 SDO 共用字段编码。只读任务已发布的反馈，不提交控制请求。
void od_pack_status(uint8_t data[OD_STATUS_BYTES])
{
    taskENTER_CRITICAL();
    status(data);
    data[2] = 1;
    data[3] = sys_fb.calibrated;
    state(data + 4);
    action(data + 8);
    data[12] = sys_fb.op[OP_ZERO];
    data[13] = sys_fb.op[OP_CALIB];
    data[14] = sys_fb.op[OP_IDENT];
    data[15] = sys_fb.op[OP_SAVE];
    const sys_errors_t errors = sys_errors();
    word(data + 16, errors.primary);
    word(data + 20, errors.active);
    word(data + 24, errors.latched);
    word(data + 28, sys_fb.dirty_groups);
    taskEXIT_CRITICAL();
}

static bool effective_r(uint8_t *data)
{
    const float value = axis_fb.resistance.valid ? axis_fb.resistance.effective_ohm : 0.0f;
    memcpy(data, &value, sizeof(value));
    return true;
}

static bool winding_c(uint8_t *data)
{
    const float value = axis_fb.winding.valid ? axis_fb.winding.winding_c : 0.0f;
    memcpy(data, &value, sizeof(value));
    return true;
}

// 只注册对外 SDO 对象。索引严格递增。读取优先使用对象地址，无地址时调用取值函数。
// 配置写入由主任务仲裁单键保存，控制字不落盘。
const OD_entry_t ODList[] = {
    {0x2000,       2, ATTR_RAM | ATTR_R,      &mc_error_placeholder,                      NULL},
    {OD_CONTROL,   2, ATTR_RAM | ATTR_RW,     &control_word,                              control},
    {OD_NODE_ID,   1, ATTR_PARAM | ATTR_RW,   &node_id,                                   NULL},
    {OD_STATUS,    2, ATTR_RAM | ATTR_R,      NULL,                                       status},
    {OD_ZERO,      1, ATTR_RAM | ATTR_R,      &sys_fb.op[OP_ZERO],                        NULL},
    {OD_CALIB,     1, ATTR_RAM | ATTR_R,      &sys_fb.op[OP_CALIB],                       NULL},
    {OD_IDENT,     1, ATTR_RAM | ATTR_R,      &sys_fb.op[OP_IDENT],                       NULL},
    {OD_SAVE,      1, ATTR_RAM | ATTR_RW,     &sys_fb.op[OP_SAVE],                        save},
    {OD_PHASE,     1, ATTR_RAM | ATTR_R,      &sys_fb.phase,                              NULL},
    {0x2110,       4, ATTR_RAM | ATTR_R,      NULL,                                       state},
    {0x2111,       4, ATTR_RAM | ATTR_R,      NULL,                                       action},
    {0x2113,       4, ATTR_RAM | ATTR_R,      &axis_fb.vbus_v,                            NULL},
    {0x2114,       4, ATTR_RAM | ATTR_R,      &axis_fb.iq_cmd_a,                          NULL},
    {0x2115,       4, ATTR_RAM | ATTR_R,      &axis_fb.iq_measured_a,                     NULL},
    {0x2116,       4, ATTR_RAM | ATTR_R,      &axis_fb.peak_current_a,                    NULL},
    {0x2117,       4, ATTR_RAM | ATTR_R,      NULL,                                       fault},
    {0x2118,       4, ATTR_RAM | ATTR_R,      &sys_fb.identified.resistance_ohm,          NULL},
    {0x2119,       4, ATTR_RAM | ATTR_R,      &sys_fb.identified.ld_h,                    NULL},
    {0x211A,       4, ATTR_RAM | ATTR_R,      &sys_fb.identified.lq_h,                    NULL},
    {0x211B,       4, ATTR_RAM | ATTR_R,      &sys_fb.identified.flux_wb,                 NULL},
    {0x211C,       4, ATTR_RAM | ATTR_R,      &sys_fb.calibration_result,                 NULL},
    {0x211D,       4, ATTR_RAM | ATTR_R,      &sys_fb.zero_result,                        NULL},
    {0x211E,       4, ATTR_RAM | ATTR_R,      NULL,                                       receipt_read},
#ifdef GD_CONSOLE
    {0x211F, 4, ATTR_RAM | ATTR_R, NULL, joint_status},
    {0x2120, 4, ATTR_RAM | ATTR_R, NULL, joint_ab},
    {0x2121, 4, ATTR_RAM | ATTR_R, NULL, joint_c},
#endif
    {0x2200,       4, ATTR_PARAM | ATTR_RW,   &axis_current_cfg.current_limit_a,          NULL},
    {0x2201,       4, ATTR_PARAM | ATTR_RW,   &axis_current_cfg.modulation,               NULL},
    {0x2202,       4, ATTR_PARAM | ATTR_RW,   &axis_current_cfg.id_bw_hz,                 NULL},
    {0x2203,       4, ATTR_PARAM | ATTR_RW,   &axis_current_cfg.iq_bw_hz,                 NULL},
    {0x2204,       4, ATTR_PARAM | ATTR_RW,   &axis_current_cfg.pwm_delay_s,              NULL},


    {0x2205,       4, ATTR_PARAM | ATTR_RW,   &axis_cfg.mit_limit_nm,                     NULL},
    {0x2206,       1, ATTR_PARAM | ATTR_RW,   &axis_cfg.mit_reverse,                      NULL},
#ifdef GD_CONSOLE
    {0x2207, 4, ATTR_PARAM | ATTR_RW, &axis_current_cfg.dead_ns, NULL},
    {0x2208, 1, ATTR_PARAM | ATTR_RW, &axis_current_cfg.dead_enable, NULL},
    {0x2210, 4, ATTR_PARAM | ATTR_RW, &axis_current_cfg.ifc, NULL},
    {0x2211, 4, ATTR_PARAM | ATTR_RW, &axis_current_cfg.vfc, NULL},
    {0x2212, 4, ATTR_PARAM | ATTR_RW, &axis_current_cfg.mfc, NULL},
    {0x2213, 4, ATTR_PARAM | ATTR_RW, &axis_current_cfg.bfc, NULL},
#endif
    {0x2220,       4, ATTR_PARAM | ATTR_RW,   &axis_encoder_calib_cfg.align_current_a,    NULL},

    {0x2226,       1, ATTR_PARAM | ATTR_RW,   &axis_encoder_calib_cfg.kind,               NULL},
    {0x2230,       4, ATTR_PARAM | ATTR_RW,   &axis_offline_ident_cfg.current_limit_a,    NULL},

    {0x2250,       2, ATTR_PARAM | ATTR_RW,   &axis_encoder_cfg.pole_pairs,               NULL},
    {0x2251,       4, ATTR_PARAM | ATTR_RW,   &axis_encoder_cfg.gear_ratio,               NULL},
    {0x2252,       4, ATTR_PARAM | ATTR_RW,   &axis_encoder_cfg.pll_bw_hz,                NULL},
    {0x2253,       2, ATTR_PARAM | ATTR_RW,   &axis_encoder_cfg.pri_teeth,                NULL},
    {0x2254,       2, ATTR_PARAM | ATTR_RW,   &axis_encoder_cfg.sec_teeth,                NULL},
    {0x2255,       1, ATTR_PARAM | ATTR_RW,   &axis_encoder_cfg.pri_reverse,              NULL},
    {0x2256,       1, ATTR_PARAM | ATTR_RW,   &axis_encoder_cfg.sec_reverse,              NULL},
    {0x2257,       2, ATTR_PARAM | ATTR_RW,   &axis_encoder_cfg.pri_zero,                 NULL},
    {0x2258,       2, ATTR_PARAM | ATTR_RW,   &axis_encoder_cfg.sec_zero,                 NULL},
    {0x2259,       2, ATTR_PARAM | ATTR_RW,   &axis_encoder_cfg.electrical_zero,          NULL},
    {0x225A,       4, ATTR_PARAM | ATTR_RW,   &axis_encoder_cfg.sin2_counts,              NULL},
    {0x225B,       4, ATTR_PARAM | ATTR_RW,   &axis_encoder_cfg.cos2_counts,              NULL},

    {0x2260,       4, ATTR_PARAM | ATTR_RW,   &axis_resistance_cfg.min_current_a,         NULL},
    {0x2261,       4, ATTR_PARAM | ATTR_RW,   &axis_resistance_cfg.min_step_a,            NULL},
    {0x2262,       4, ATTR_PARAM | ATTR_RW,   &axis_resistance_cfg.winding_ref_ohm,       NULL},
    {0x2263,       4, ATTR_PARAM | ATTR_RW,   &axis_resistance_cfg.reference_c,           NULL},
    {0x2264,       4, ATTR_PARAM | ATTR_RW,   &axis_resistance_cfg.series_ohm,            NULL},


    {0x2270,       4, ATTR_PARAM | ATTR_RW,   &axis_protection_cfg.motor_trip_c,          NULL},
    {0x2271,       4, ATTR_PARAM | ATTR_RW,   &axis_protection_cfg.driver_trip_c,         NULL},
    {0x2272,       4, ATTR_PARAM | ATTR_RW,   &axis_protection_cfg.winding_trip_c,        NULL},
    {0x2273,       4, ATTR_PARAM | ATTR_RW,   &axis_protection_cfg.recovery_pct,          NULL},
    {0x2279,       4, ATTR_PARAM | ATTR_RW,   &axis_protection_cfg.vbus_low_v,            NULL},
    {0x227A,       4, ATTR_PARAM | ATTR_RW,   &axis_protection_cfg.vbus_high_v,           NULL},
    {0x2300,       4, ATTR_PARAM | ATTR_RW,   &axis_current_cfg.resistance_ohm,           NULL},
    {0x2301,       4, ATTR_PARAM | ATTR_RW,   &axis_current_cfg.ld_h,                     NULL},
    {0x2302,       4, ATTR_PARAM | ATTR_RW,   &axis_current_cfg.lq_h,                     NULL},
    {0x2303,       4, ATTR_PARAM | ATTR_RW,   &axis_current_cfg.flux_wb,                  NULL},

    {0x2504,       4, ATTR_RAM | ATTR_R,      NULL,                                       active},
    {0x2505,       4, ATTR_RAM | ATTR_R,      NULL,                                       latched},
    {0x2506,       4, ATTR_RAM | ATTR_R,      NULL,                                       loaded},
    {0x2507,       4, ATTR_RAM | ATTR_R,      NULL,                                       failed},
    {0x2508,       4, ATTR_RAM | ATTR_R,      &axis_fb.kt_nm_a,                           NULL},

    {0x2532,       4, ATTR_RAM | ATTR_R,      NULL,                                       effective_r},
    {0x2533,       4, ATTR_RAM | ATTR_R,      NULL,                                       winding_c},
};

const size_t ODObjsCount = sizeof ODList / sizeof ODList[0];
