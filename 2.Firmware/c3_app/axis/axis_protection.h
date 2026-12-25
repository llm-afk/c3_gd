#ifndef AXIS_PROTECTION_H
#define AXIS_PROTECTION_H

#include "axis_misc.h"
#include <stdbool.h>

// Estimate only by default. OD 0x2272 remains stored but cannot enable bit 19.
#ifndef AXIS_WINDING_TRIP_ENABLED
#define AXIS_WINDING_TRIP_ENABLED 0
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    AXIS_FAULT_NONE,
    AXIS_FAULT_PWM_STATE,
    AXIS_FAULT_CURRENT_OFFSET,
    AXIS_FAULT_ENCODER,
    AXIS_FAULT_COMMAND = 5,
    AXIS_FAULT_CONFIG,
    AXIS_FAULT_CURRENT,
    AXIS_FAULT_TIMEOUT,
    AXIS_FAULT_TEMPERATURE,
    AXIS_FAULT_BREAK,
#ifndef GD_CONSOLE
    AXIS_FAULT_NTC,
#endif
    // GD reserves bit 11. Missing readings use the per-channel PDO sentinel.
    AXIS_FAULT_UNCALIBRATED = 12,
    AXIS_FAULT_PWM_DMA = 15, // 13 and 14 retired, preserve wire IDs
    AXIS_FAULT_PWM_DEADLINE,
    AXIS_FAULT_PWM_WINDOW,
    AXIS_FAULT_DRIVER_TEMP = 18,
    AXIS_FAULT_CAN_TIMEOUT = 20,
    AXIS_FAULT_UNDERVOLTAGE = 21,
    AXIS_FAULT_OVERVOLTAGE = 22,
    AXIS_FAULT_ADC_INIT = 23,
    AXIS_FAULT_WINDING_TEMP = 19, // 仅软件清错，不加入 NTC 自动恢复掩码
} axis_fault_t;

#define AXIS_FAULT_BIT(code) (1u << (code))
#define AXIS_NTC_TRIP_MASK (AXIS_FAULT_BIT(AXIS_FAULT_TEMPERATURE) | AXIS_FAULT_BIT(AXIS_FAULT_DRIVER_TEMP))
#define AXIS_RESET_REQUIRED_MASK (AXIS_FAULT_BIT(AXIS_FAULT_CONFIG) | \
    AXIS_FAULT_BIT(AXIS_FAULT_BREAK) | AXIS_FAULT_BIT(AXIS_FAULT_PWM_DMA) | \
    AXIS_FAULT_BIT(AXIS_FAULT_PWM_DEADLINE) | AXIS_FAULT_BIT(AXIS_FAULT_PWM_WINDOW))

typedef struct {
    float motor_trip_c;       // 电机 NTC 停机阈值 (°C)
    float driver_trip_c;      // 驱动器 NTC 停机阈值 (°C)
    uint32_t reserved[7]; // Retain legacy FlashDB layout.
    float winding_trip_c;
    float recovery_pct;
    float vbus_low_v, vbus_high_v;
} axis_protection_cfg_t;

typedef struct {
    float motor_c, driver_c, winding_c;
    bool winding_valid;
} axis_protection_fb_t;

typedef struct {
    uint32_t active;          // 当前保护条件位图，锁存与清除由 axis 管理
} axis_protection_output_t;

extern axis_protection_cfg_t axis_protection_cfg;
extern axis_protection_fb_t axis_protection_fb;
extern axis_protection_output_t axis_protection_output;

bool axis_protection_config_valid(const axis_protection_cfg_t *cfg);
void axis_protection_init(void);
void axis_protection_loop(void);

#ifdef __cplusplus
}
#endif
#endif
