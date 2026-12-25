#include "sys_update.h"
#ifdef GD_CONSOLE
#include "gd_board.h"
#endif
#ifdef GD_SWEEP
#include "gd_sweep.h"
#endif
#include "sys_control.h"
#include "sys_params.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>
#include <math.h>

enum { NO_ACTION, ACCEPTED, DENIED, MALFORMED };

sys_status_t sys_fb;
// 仅 System 修改。保留 ELF 全局符号供调试器和主机回归使用，不在公共头中声明。
axis_cmd_t axis_cmd;
static uint8_t system_phase(void);

sys_errors_t sys_errors(void)
{
    sys_errors_t errors = sys_fault_read(sys_fb.calibrated);
    if (sys_fields_pending()) {
        errors.active |= AXIS_FAULT_BIT(AXIS_FAULT_CONFIG);
        errors.latched |= AXIS_FAULT_BIT(AXIS_FAULT_CONFIG);
        if (!axis_fb.fault) errors.primary = (axis_fault_t)__builtin_ctz(sys_error_bits(errors));
    }
    return errors;
}

typedef struct {
    sys_action_t action;
    axis_state_t state;
    axis_task_t task;
    uint8_t op;
    uint8_t dirty_group; // 仅匹配的成功回执会置位
} action_entry_t;

// 一次性命令只在这里映射到状态。有完成回执的动作才占用 op 槽。
static const action_entry_t actions[] = {
#ifdef GD_SWEEP
    {SYS_SWEEP, AXIS_SWEEP, AXIS_TASK_NONE, OP_COUNT, PARAM_COUNT},
#endif
    {SYS_ENABLE,    AXIS_MIT,           AXIS_TASK_NONE,          OP_COUNT, PARAM_COUNT},
    {SYS_DISABLE,   AXIS_IDLE,          AXIS_TASK_NONE,          OP_COUNT, PARAM_COUNT},
    {SYS_CLEAR,     AXIS_INIT,          AXIS_TASK_NONE,          OP_COUNT, PARAM_COUNT},
    {SYS_ZERO,      AXIS_IDLE,  AXIS_TASK_ZERO,          OP_ZERO,  PARAM_ENCODER},
    {SYS_CALIBRATE, AXIS_ENCODER_CALIB, AXIS_TASK_ENCODER_CALIB, OP_CALIB, PARAM_ENCODER},
    {SYS_IDENTIFY,  AXIS_OFFLINE_IDENT, AXIS_TASK_OFFLINE_IDENT, OP_IDENT, PARAM_CURRENT},
};

static const action_entry_t *find_action(sys_action_t action)
{
    for (size_t i = 0; i < sizeof actions / sizeof actions[0]; ++i)
        if (actions[i].action == action) return &actions[i];
    return NULL;
}

static const action_entry_t *queued;
// 仅在任务临界区更新。后续命令覆盖回执，旧任务仍通过独立 op 结算。
static struct {
    uint16_t ticket;
    uint8_t code, status;
    uint32_t sequence;
} receipt;

uint32_t sys_action_receipt(void)
{
    return ((uint32_t)receipt.ticket << 16) | ((uint32_t)receipt.status << 8) | receipt.code;
}
static struct {
    const action_entry_t *entry;
    uint32_t sequence;
} running;
static uint32_t saving;
static bool preserve_dirty;
static unsigned awaiting_idle;
static volatile unsigned restart_ticks;

// 旧地址的写应答进入发送队列后，保留 200 ms，再由主任务复核关桥。
void sys_node_restart_arm(void)
{
    restart_ticks = 200;
}

bool sys_node_restart_due(void)
{
    if (!restart_ticks) return false;
    if (restart_ticks > 1) { --restart_ticks; return false; }
    if (!sys_idle_requested() || sys_params_busy() || axis_fb.pwm_enabled ||
        axis_ops.read_pwm_state()) return false;
    restart_ticks = 0;
    return true;
}
static bool invalid_target;
enum { STILL_MS = 500 };
static unsigned still_ticks, upload_idle_ticks, prepare_ticks;

// 调用方持有临界区。RAM 修改和显式保存共用失能、空闲、关桥检查。
static bool can_edit(void)
{
    return !restart_ticks && !saving && !running.entry && !queued && !invalid_target &&
           !sys_params_busy() && sys_params_idle_confirmed();
}

bool sys_encoder_dirty(void)
{
    return (sys_fb.dirty_groups & (1u << PARAM_ENCODER)) != 0;
}

static void mark_dirty(unsigned group)
{
    sys_fb.dirty_groups |= 1u << group;
}

bool sys_write_param(void *ram, const uint8_t *data, unsigned size)
{
    const sys_field_t *field = sys_field_find(ram, size);
    if (!field || !data || (size != 1 && size != 2 && size != 4) ||
        (field->valid && !field->valid(data))) return false;

    taskENTER_CRITICAL();
    bool accepted = can_edit();
    if (accepted && memcmp(ram, data, size)) {
        accepted = sys_field_apply(field, data);
        if (accepted) {
            mark_dirty(field->group);
            // Do not reuse a target expressed in the previous host frame.
            if (ram == &axis_cfg.mit_reverse) axis_cmd.mit = (axis_mit_cmd_t){0};
            if (sys_field_invalidates_calibration(field)) {
                sys_fb.calibrated = false;
                sys_fb.phase = system_phase();
            }
        }
    }
    taskEXIT_CRITICAL();
    return accepted;
}

static void update_save_status(void);

// SDO commits just this key, even when the same value was already applied by
// identification. A single-key write cannot acknowledge other dirty fields.
bool sys_write_config(void *ram, const uint8_t *data, unsigned size)
{
    const sys_field_t *field = sys_field_find(ram, size);
    if (!field) return false;
    taskENTER_CRITICAL();
    const uint32_t mask = 1u << field->group;
    const bool dirty = (sys_fb.dirty_groups & mask) != 0;
    bool accepted = sys_write_param(ram, data, size);
    if (accepted) {
        if (sys_fields_retry(field)) sys_fb.calibrated = false;
    } else if (can_edit() && sys_field_defer(field, data)) {
        mark_dirty(field->group);
        accepted = true;
    }
    if (accepted) {
        accepted = sys_params_request_field(field);
        if (accepted) {
            saving = mask;
            preserve_dirty = dirty;
            sys_fb.op[OP_SAVE] = OP_RUNNING;
            update_save_status();
        } else sys_fb.op[OP_SAVE] = OP_FAILED;
        sys_fb.phase = system_phase();
    }
    taskEXIT_CRITICAL();
    return accepted;
}

static bool begin_save(unsigned group)
{
    if (saving) return false;
    const bool all = group == PARAM_COUNT;
    const bool accepted = can_edit() && axis_config_valid() &&
        (all ? sys_params_request_all() : sys_params_request_save(group));
    if (accepted) {
        saving = all ? (1u << PARAM_COUNT) - 1u : 1u << group;
        sys_fb.phase = system_phase();
    }
    sys_fb.op[OP_SAVE] = accepted ? OP_RUNNING : OP_REJECTED;
    return accepted;
}

bool sys_save_request(void)
{
    taskENTER_CRITICAL();
    const bool accepted = begin_save(PARAM_COUNT);
    taskEXIT_CRITICAL();
    return accepted;
}

bool sys_save_group(unsigned group)
{
    if (group >= PARAM_COUNT) return false;
    taskENTER_CRITICAL();
    const bool accepted = begin_save(group);
    taskEXIT_CRITICAL();
    return accepted;
}

// 调用方在临界区内保留升级窗口，不隐式保存 RAM 参数。
bool sys_update_permitted(void)
{
    if (restart_ticks || saving || running.entry || queued || invalid_target || sys_params_busy())
        return false;
    return (sys_update_idle() && upload_idle_ticks >= 2) || still_ticks >= STILL_MS;
}

bool sys_idle_requested(void)
{
    return axis_cmd.state == AXIS_IDLE && !axis_cmd.zero;
}

// 快照和实时关桥状态都要成立。任务结束时尚未收到 IDLE 回执，也可核对关桥。
static bool bridge_off(void)
{
    return !axis_fb.pwm_enabled && !axis_ops.read_pwm_state() &&
           !axis_fb.protection.active && !axis_ops.read_pwm_trip();
}

static bool idle_acknowledged(void)
{
    return sys_idle_requested() && axis_cmd.sequence == axis_fb.sequence &&
           axis_fb.state == AXIS_IDLE && bridge_off();
}

// A latched error need not be cleared for IAP. Never waive the physical bridge checks.
bool sys_update_idle(void)
{
    const uint32_t unsafe = AXIS_FAULT_BIT(AXIS_FAULT_UNDERVOLTAGE) |
                            AXIS_FAULT_BIT(AXIS_FAULT_OVERVOLTAGE) |
                            AXIS_FAULT_BIT(AXIS_FAULT_ADC_INIT);
    return idle_acknowledged() && !(axis_fb.fault_active & unsafe);
}

bool sys_idle_confirmed(void)
{
    return idle_acknowledged() && !axis_fb.fault_latched;
}

// 执行许可仅由主任务在消费时判断。
bool sys_action_ready(sys_action_t action)
{
    const action_entry_t *request = find_action(action);
    if (!request) return false;
    if (action == SYS_DISABLE) return true;
    if (queued || invalid_target) return false;
    if (restart_ticks || running.entry || saving || sys_params_busy() || !idle_acknowledged()) return false;
#ifdef GD_SWEEP
    if (request->action!=SYS_CLEAR && (request->action!=SYS_SWEEP || !gd_sweep_queued() ||
        sys_update_state()!=UPDATE_IDLE)) return false;
#elif defined(GD_CONSOLE)
    // Full validation (including all 128 knots) before publishing the command.
    // The single supervisor excludes parameter writes until idle is acknowledged.
    if(action!=SYS_CLEAR && !axis_config_valid())return false;
    // Calibration needs fresh physical sensors, MIT also needs a sealed rotor model.
    if (action==SYS_ZERO) {
        if (!axis_fb.encoder.sec_valid || sys_update_state()!=UPDATE_IDLE) return false;
    } else if(action==SYS_CALIBRATE || action==SYS_ENABLE){
        if (sys_update_state()!=UPDATE_IDLE || axis_fb.encoder.pair.fresh!=3 ||
            (action==SYS_CALIBRATE && !axis_fb.encoder.sec_valid) || (action==SYS_ENABLE && (!sys_fb.calibrated || !axis_fb.encoder.pri_valid)))return false;
    } else if (action!=SYS_CLEAR && action!=SYS_IDENTIFY) return false;
    if (action==SYS_IDENTIFY && (sys_update_state()!=UPDATE_IDLE ||
        axis_fb.vbus_v<20 || axis_fb.vbus_v>40)) return false;
#endif
    if (request->action == SYS_CLEAR) return sys_fault_can_clear(false);
    return sys_fault_allows(sys_errors(), request->state);
}

bool sys_request(sys_action_t action)
{
    const action_entry_t *request = find_action(action);
    if (!request) return false;
    taskENTER_CRITICAL();
    const bool accepted = action == SYS_DISABLE ||
#ifdef GD_SWEEP
        (!queued && sys_action_ready(action));
#else
        !queued;
#endif
    if (accepted) {
        queued = request;
        ++receipt.ticket;
        receipt.code = action;
        receipt.status = OP_QUEUED;
        if (action == SYS_DISABLE) invalid_target = false;
    }
    taskEXIT_CRITICAL();
    return accepted;
}

// CAN 等任务只提交整组目标。状态与动作序号仍由 sys_loop 独占。
sys_motion_t sys_exchange_target(const axis_mit_cmd_t *target)
{
    const bool valid = axis_mit_valid(target);
    taskENTER_CRITICAL();
    const float sign = axis_cfg.mit_reverse ? -1.0f : 1.0f;
    if (sys_update_state() == UPDATE_IDLE) {
        // 本拍发生过非法目标就必须交给主任务处理，后到的合法帧不能抵消。
        if (valid) {
            axis_mit_cmd_t command = *target;
            command.position_rad *= sign;
            command.speed_rad_s *= sign;
            command.torque_nm *= sign;
            axis_cmd.mit = command;
        } else invalid_target = true;
    }
    const sys_errors_t errors = sys_errors();
    const sys_motion_t feedback = {
        .position_rad = sign * axis_fb.position_rad,
        .speed_rad_s = sign * axis_fb.speed_rad_s,
        .output_torque_nm = sign * axis_fb.output_torque_nm,
        .motor_c = axis_fb.motor_c,
        .driver_c = axis_fb.driver_c,
        .errors = sys_error_bits(errors),
    };
    taskEXIT_CRITICAL();
    return feedback;
}

// Only the supervisor selects a new action. Target and heartbeat updates keep its ID.
static void select_state(axis_state_t state)
{
    if (state == AXIS_IDLE && axis_cmd.state != AXIS_IDLE)
        axis_cmd.mit = (axis_mit_cmd_t){0};
    if (axis_cmd.state == state && !axis_cmd.zero) return;
    axis_cmd.zero = false;
    axis_cmd.state = state;
    ++axis_cmd.sequence;
}

static void consume_action(const action_entry_t *request, bool fresh)
{
    const bool has_task = request->task != AXIS_TASK_NONE;
    if (!fresh || !sys_action_ready(request->action)) {
        sys_fb.result = DENIED;
        if (has_task && running.entry != request) sys_fb.op[request->op] = OP_REJECTED;
        return;
    }
    if (request->action == SYS_ZERO) {
        axis_cmd.zero = true;
        ++axis_cmd.sequence;
    } else select_state(request->state);
    sys_fb.result = ACCEPTED;
    if (!has_task) return;
    if (request->op == OP_CALIB) sys_fb.calibrated = false;
    running.entry = request;
    running.sequence = axis_cmd.sequence;
    sys_fb.op[request->op] = OP_RUNNING;
}

static void sys_cmd_update(bool fresh, uint32_t stop_events)
{
    const action_entry_t *request = queued;
    queued = NULL;
    // 断链事件不伪造控制字。即使首帧已经清位，也撤销排队动作和预装目标。
    if (stop_events && (!request || request->action != SYS_DISABLE)) {
        if (request) {
            sys_fb.action = request->action;
            consume_action(request, false);
            receipt.status = OP_REJECTED;
        }
        invalid_target = false;
        axis_cmd.mit = (axis_mit_cmd_t){0};
        select_state(AXIS_IDLE);
        return;
    }
    // 失能和非法目标不依赖新反馈。采样恢复后不得补执行未确认或仅预装的动作。
    if (!sys_idle_requested() && axis_cmd.state != AXIS_INIT && !sys_params_busy()) {
        const bool lost = !fresh && (axis_cmd.sequence != axis_fb.sequence || !axis_ops.read_pwm_state());
        // 快环已停机时先按序号结算失败回执，避免将失败误记为主动取消。
        if (lost || (!axis_fb.fault_latched && !sys_fault_allows(sys_errors(), axis_cmd.state))) {
            if (lost) sys_fb.result = DENIED;
            select_state(AXIS_IDLE);
        }
    }
    if (request || invalid_target) {
        sys_fb.action = request ? request->action : NO_ACTION;
        if (sys_fb.action == SYS_DISABLE || invalid_target) {
            sys_fb.result = sys_fb.action == SYS_DISABLE ? ACCEPTED : MALFORMED;
            axis_cmd.mit = (axis_mit_cmd_t){0};
            select_state(AXIS_IDLE);
        } else {
            consume_action(request, fresh);
        }
        if (request) {
            receipt.status = sys_fb.result == ACCEPTED ? OP_RUNNING : OP_REJECTED;
            receipt.sequence = axis_cmd.sequence;
        }
    }
    invalid_target = false;
}

// 回执可能在新命令发出后才被读取。只匹配原动作，不能用当前命令序号替代。
static axis_task_status_t task_receipt(void)
{
    if (axis_fb.task_sequence != running.sequence || axis_fb.task != running.entry->task)
        return AXIS_TASK_IDLE;
    return axis_fb.task_status;
}

static void finish_task(uint8_t result)
{
    const action_entry_t *entry = running.entry;
    sys_fb.op[entry->op] = result;
    if (receipt.status == OP_RUNNING && receipt.code == entry->action &&
        receipt.sequence == running.sequence) receipt.status = result;
    if (result == OP_SUCCESS) {
        // Only a matched success receipt may replace a published result.
        if (entry->op == OP_IDENT) {
            sys_fb.identified = axis_fb.result.motor;
        } else if (entry->op == OP_CALIB) {
            sys_fb.calibrated = true;
            sys_fb.calibration_result = axis_fb.result.encoder.electrical_zero |
                ((uint32_t)axis_fb.result.encoder.pri_reverse << 16) |
                ((uint32_t)axis_fb.result.encoder.sec_reverse << 17);
        } else if (entry->op == OP_ZERO) {
            // Use the committed direction-corrected references, not the latest raw sample.
            sys_fb.zero_result = axis_encoder_cfg.pri_zero | ((uint32_t)axis_encoder_cfg.sec_zero << 16);
        }
#ifdef GD_CONSOLE
        // Results are read-only RAM. The host commits each selected OD field.
        if (entry->op != OP_IDENT)
#endif
        {
        mark_dirty(entry->dirty_group);
        saving = 1u << entry->dirty_group;
        awaiting_idle = 100;
        sys_fb.op[OP_SAVE] = OP_RUNNING;
        }
    }
    running.entry = NULL;
    select_state(AXIS_IDLE);
}

// 返回值只授权本拍快环提交。完成回执和授权不是同一个事件。
static bool reconcile_feedback(bool fresh)
{
#ifdef GD_CONSOLE
    // A stopped ADC never publishes another fast-loop acknowledgement.
    if ((gd_stage==5 || gd_stage==7) && running.entry) {
        finish_task(OP_FAILED);
        return false;
    }
#endif
    if (!fresh) return false;
    const bool acknowledged = axis_fb.sequence == axis_cmd.sequence;
    if (running.entry) {
        const axis_task_status_t status = task_receipt();
        const bool cancelled = axis_cmd.sequence != running.sequence;
        if (status == AXIS_TASK_SUCCESS) {
            // 结果已在快环生效，随后或同拍到来的失能不可抹掉成功记录。
            finish_task(OP_SUCCESS);
        } else if (!acknowledged) {
            return false;
        } else if (cancelled || status == AXIS_TASK_INTERRUPTED) {
            finish_task(OP_INTERRUPTED);
        } else if (!axis_fb.fault_latched && status == AXIS_TASK_RUNNING) {
            return false;
        } else if (status == AXIS_TASK_PENDING && !axis_fb.fault_latched &&
                   bridge_off() && !axis_fb.fault_active && !sys_params_busy()) {
            return true;
        } else {
            finish_task(OP_FAILED);
        }
    }
    if (!acknowledged) return false;
    if (axis_fb.fault_latched) {
        const bool cooled = sys_fault_can_clear(true);
        select_state(cooled && axis_cmd.state == AXIS_IDLE ? AXIS_INIT : AXIS_IDLE);
    } else if (axis_fb.state == AXIS_IDLE) {
        select_state(AXIS_IDLE);
    }
    return false;
}

// 失败保留 RAM 和未保存标志。批量请求只清除已成功的组。
static void update_save_status(void)
{
    if (!saving) return;
    // 算法提交时 IDLE 序号可能尚未回执。等待存储任务的连续关桥确认。
    if (awaiting_idle) {
        if (!axis_fb.fault_latched && !sys_params_idle_confirmed() && --awaiting_idle) return;
        awaiting_idle = false;
        if (axis_fb.fault_latched || !sys_params_request_save((unsigned)__builtin_ctz(saving))) {
            sys_fb.op[OP_SAVE] = OP_FAILED;
            saving = 0;
            return;
        }
    }
    if (sys_params_status.request & saving) return;
    const uint32_t done = saving & sys_params_status.saved & ~sys_params_status.failed;
    if (!preserve_dirty) sys_fb.dirty_groups &= ~done;
    preserve_dirty = false;
    sys_fb.op[OP_SAVE] = done == saving ? OP_SUCCESS : OP_FAILED;
    saving = 0;
}

static uint8_t system_phase(void)
{
    if (axis_fb.fault_latched) return SYS_FAULT;
    if (axis_fb.state == AXIS_INIT) return SYS_SELF_CHECK;
    if (saving || sys_params_busy()) return SYS_SERVICE;
    if (sys_error_bits(sys_errors())) return SYS_FAULT;
    return SYS_READY;
}

static void update_admission(bool fresh)
{
    const bool idle = fresh && sys_update_idle();
    if (!idle) upload_idle_ticks = 0;
    else if (upload_idle_ticks < 3) ++upload_idle_ticks;
    const bool still = fresh && axis_cmd.state == AXIS_MIT && axis_fb.state == AXIS_MIT &&
        axis_cmd.sequence == axis_fb.sequence && axis_fb.pwm_enabled &&
        axis_fb.encoder.pri_valid && axis_fb.encoder.sec_valid &&
        fabsf(axis_fb.speed_rad_s) <= .1f && fabsf(axis_fb.iq_cmd_a) <= 1.f &&
        fabsf(axis_fb.iq_measured_a) <= 1.f;
    if (!still) still_ticks = 0;
    else if (still_ticks < STILL_MS) ++still_ticks;

    if (!sys_update_preparing()) {
        prepare_ticks = 0;
        return;
    }
    // Only the supervisor can stop MIT. Never wait for a moving axis to slow down.
    if (!fresh || ++prepare_ticks > 20) {
        sys_update_prepared(false);
    } else if (prepare_ticks == 1) {
        if (still_ticks < STILL_MS) sys_update_prepared(false);
        else select_state(AXIS_IDLE);
    } else if (idle && upload_idle_ticks >= 3) {
        // Allow the storage guard to observe both idle ticks before servicing BEGIN.
        if (prepare_ticks >= 4) sys_update_prepared(true);
    }
}

// 等 Axis 确认实际输出。校准、辨识和标零由 finish_task 按任务序号结算。
static void confirm_output(void)
{
    if (receipt.status != OP_RUNNING) return;
    if (receipt.code == SYS_DISABLE) {
        if (!axis_fb.pwm_enabled && !axis_ops.read_pwm_state()) receipt.status = OP_SUCCESS;
        return;
    }
    if (receipt.code != SYS_ENABLE && receipt.code != SYS_CLEAR) return;
    if (receipt.sequence != axis_cmd.sequence) {
        receipt.status = OP_INTERRUPTED;
    } else if (axis_fb.sequence == receipt.sequence) {
        if (axis_fb.fault_latched || axis_fb.fault_active) receipt.status = OP_FAILED;
        else if (receipt.code == SYS_ENABLE) {
            if (axis_fb.state != AXIS_MIT) receipt.status = OP_FAILED;
            else if (axis_fb.pwm_enabled && axis_ops.read_pwm_state()) receipt.status = OP_SUCCESS;
        } else if (axis_fb.state == AXIS_IDLE) receipt.status = OP_SUCCESS;
    }
}

void sys_loop(void)
{
    const bool fresh = axis_collect();
    taskENTER_CRITICAL();
    const uint32_t stop_events = sys_fault_take_stop();
    sys_cmd_update(fresh, stop_events);
    update_admission(fresh);
    taskEXIT_CRITICAL();

    const bool hold = sys_params_poll(fresh);
    taskENTER_CRITICAL();
    if (fresh) confirm_output();
    const bool accept_result = !hold && reconcile_feedback(fresh);
    update_save_status();

    // 存储窗口强制失能，不覆盖原请求，便于写前复核识别异常命令。
    const axis_cmd_t off = {.state = AXIS_IDLE, .sequence = axis_cmd.sequence};
    axis_publish(hold ? &off : &axis_cmd, accept_result);

    sys_fb.phase = system_phase();
    const sys_errors_t errors = sys_errors();
    sys_fb.updating = sys_update_state() != UPDATE_IDLE;
    taskEXIT_CRITICAL();

    sys_fault_update(errors, stop_events);
}
