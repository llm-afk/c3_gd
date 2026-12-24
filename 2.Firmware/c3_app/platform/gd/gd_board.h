#pragma once
#include <stdint.h>
#define IRQ_PRIORITY_RTOS_API 5u
#define IRQ_PRIORITY_RTOS 15u
#include <stdbool.h>
extern volatile uint32_t gd_diag[19], gd_stage, gd_gate_failure;
void gd_check_sampling(void);
bool gd_can_init(void);
void Peripherals_Init(void);
void Platform_RtosFail(void);
