#ifndef SYS_FAULT_H
#define SYS_FAULT_H

#include "axis.h"

typedef enum {
    SYS_OK,
    SYS_UNCALIBRATED,        // 仅允许执行校准
    SYS_STOPPED,             // 系统要求停机，按故障类型恢复
    SYS_RESET_REQUIRED,      // 硬件刹车或启动配置错误，软件不得重新开桥
} sys_severity_t;

typedef struct {
    sys_severity_t severity;
    uint32_t trips;
    uint32_t last_errors;
    axis_fb_t last_trip;     // 最近一次触发停机时的反馈，清故障后仍保留
} sys_fault_status_t;

extern sys_fault_status_t sys_fault_status;

typedef struct {
    uint32_t active, latched;
    axis_fault_t primary;
} sys_errors_t;

static inline uint32_t sys_error_bits(sys_errors_t e) { return e.active | e.latched; }

// RX 中断只更新时间和断链事件。主任务在临界区内检查并消费事件。
void sys_can_rx_isr(uint32_t now_ms);
void sys_can_tick(uint32_t now_ms);
uint32_t sys_fault_take_stop(void);

// 在任务临界区内读取同一组 Axis 与 System 状态。
sys_errors_t sys_fault_read(bool calibrated);
bool sys_fault_allows(sys_errors_t errors, axis_state_t state);
bool sys_fault_can_clear(bool automatic);
void sys_fault_update(sys_errors_t errors, uint32_t events);

#endif
