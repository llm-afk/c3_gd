#include "sys_fault.h"
#include "sys_led.h"
#ifdef GD_CONSOLE
#include "gd_board.h"
#endif

sys_fault_status_t sys_fault_status;

enum { CAN_TIMEOUT_MS = 1000 };
static volatile uint32_t can_last_rx;
static volatile bool can_timeout, stop_pending;
#ifdef GD_CONSOLE
static volatile bool can_seen;
#endif

void sys_can_rx_isr(uint32_t now_ms)
{
#ifdef GD_CONSOLE
    if(!can_seen){
        can_last_rx=now_ms;
        can_seen=true;
        return;
    }
#endif
    // 超时后首帧可以清位，但不能撤销本次停机。
    if (!can_timeout && now_ms - can_last_rx > CAN_TIMEOUT_MS) stop_pending = true;
    can_last_rx = now_ms;
    can_timeout = false;
}

void sys_can_tick(uint32_t now_ms)
{
#ifdef GD_CONSOLE
    if(!can_seen)return;
#endif
    if (!can_timeout && now_ms - can_last_rx > CAN_TIMEOUT_MS) {
        can_timeout = true;
        stop_pending = true;
    }
}

uint32_t sys_fault_take_stop(void)
{
    const bool stop = stop_pending;
    stop_pending = false;
    return stop ? AXIS_FAULT_BIT(AXIS_FAULT_CAN_TIMEOUT) : 0u;
}

#define UNCALIBRATED AXIS_FAULT_BIT(AXIS_FAULT_UNCALIBRATED)
#define LINK_LOST AXIS_FAULT_BIT(AXIS_FAULT_CAN_TIMEOUT)

sys_errors_t sys_fault_read(bool calibrated)
{
    // 系统位随条件解除，保持现有 PDO/SDO 对两个位图的约定。
#ifdef GD_CONSOLE
    calibrated = calibrated && axis_encoder_cfg.table.length==AXIS_ENCODER_POINTS;
#endif
    uint32_t mask = (calibrated ? 0u : UNCALIBRATED) | (can_timeout ? LINK_LOST : 0u);
#ifdef GD_CONSOLE
    if (gd_stage==4) mask |= AXIS_FAULT_BIT(AXIS_FAULT_ADC_INIT);
    if (gd_stage==7) mask |= AXIS_FAULT_BIT(AXIS_FAULT_PWM_DMA);
    if (gd_stage==5) mask |= AXIS_FAULT_BIT(axis_ops.read_pwm_trip() ? axis_ops.read_pwm_trip() : AXIS_FAULT_PWM_DEADLINE);
#endif
    const uint32_t active = axis_fb.fault_active | mask;
    const uint32_t latched = axis_fb.fault_latched | mask;
    const uint32_t bits = active | latched;
    return (sys_errors_t){
        .active = active, .latched = latched,
        .primary = axis_fb.fault ? axis_fb.fault :
                   bits ? (axis_fault_t)__builtin_ctz(bits) : AXIS_FAULT_NONE,
    };
}

bool sys_fault_allows(sys_errors_t errors, axis_state_t state)
{
#ifdef GD_CONSOLE
    const uint32_t allowed = (state == AXIS_ENCODER_CALIB || state == AXIS_OFFLINE_IDENT || state == AXIS_IDLE) ? UNCALIBRATED : 0u;
#elif defined(GD_SWEEP)
    const uint32_t allowed = state == AXIS_SWEEP ? UNCALIBRATED : 0u;
#else
    const uint32_t allowed = state == AXIS_ENCODER_CALIB ? UNCALIBRATED : 0u;
#endif
    return !(sys_error_bits(errors) & ~allowed);
}

bool sys_fault_can_clear(bool automatic)
{
    // 软件清错仅作用于轴锁存。快环在收到 INIT 时再次核对实时输入。
    const uint32_t held = axis_fb.fault_latched;
    if (!held || (held & AXIS_RESET_REQUIRED_MASK) || axis_fb.fault_active ||
        axis_fb.protection.active) return false;
    return !automatic || !(held & ~AXIS_NTC_TRIP_MASK);
}

void sys_fault_update(sys_errors_t errors, uint32_t events)
{
    sys_fault_status_t *s = &sys_fault_status;
    const uint32_t bits = sys_error_bits(errors);
    sys_severity_t severity = bits ? SYS_UNCALIBRATED : SYS_OK;
    // 已恢复的短暂断链仅保留停机记录，不延长对外错误位或灯效。
    if (s->severity < SYS_STOPPED && ((bits | events) & ~UNCALIBRATED)) {
        s->last_trip = axis_fb;
        s->last_errors = bits | events;
        ++s->trips;
    }
    if (bits & ~UNCALIBRATED)
        severity = axis_fb.fault_latched & AXIS_RESET_REQUIRED_MASK ? SYS_RESET_REQUIRED : SYS_STOPPED;
    s->severity = severity;
    const sys_led_state_t led = severity != SYS_OK ? SYS_LED_ERR : axis_fb.pwm_enabled ? SYS_LED_ON : SYS_LED_OFF;
    static sys_led_state_t last;
    if (last != led) {
        sys_led_request_state(led);
        last = led;
    }
}
