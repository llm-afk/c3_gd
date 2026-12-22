#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#ifdef C3_GD
#include "gd32c10x.h"
#include "gd_board.h"
#else
#include "n32h47x_48x_cfg.h"
#endif

#define configCPU_CLOCK_HZ                   (SystemCoreClock)
#define configTICK_RATE_HZ                   1000u
#define configTICK_TYPE_WIDTH_IN_BITS        TICK_TYPE_WIDTH_32_BITS
#define configUSE_PREEMPTION                 1
#define configMAX_PRIORITIES                 5
#define configMINIMAL_STACK_SIZE             128u
#ifdef C3_GD
#define configMAX_TASK_NAME_LEN              8
#else
#define configMAX_TASK_NAME_LEN              16
#endif

#define configSUPPORT_STATIC_ALLOCATION      1
#define configSUPPORT_DYNAMIC_ALLOCATION     0
#define configKERNEL_PROVIDED_STATIC_MEMORY  1
#define configCHECK_FOR_STACK_OVERFLOW       2
#define configUSE_IDLE_HOOK                  0
#define configUSE_TICK_HOOK                  0
#define configUSE_TIMERS                     0
#define INCLUDE_xTaskDelayUntil              1
#define INCLUDE_vTaskSuspend                 1

#define configPRIO_BITS                      __NVIC_PRIO_BITS
#define configKERNEL_INTERRUPT_PRIORITY     (IRQ_PRIORITY_RTOS << (8u - configPRIO_BITS))
#define configMAX_SYSCALL_INTERRUPT_PRIORITY (IRQ_PRIORITY_RTOS_API << (8u - configPRIO_BITS))

#define vPortSVCHandler                      SVC_Handler
#define xPortPendSVHandler                   PendSV_Handler
#define xPortSysTickHandler                  SysTick_Handler

void Platform_RtosFail(void);
#define configASSERT(condition) do { if (!(condition)) { Platform_RtosFail(); } } while (0)

#endif
