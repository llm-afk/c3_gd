#include "gd32c10x.h"
extern unsigned _sidata, _sdata, _edata, _sbss, _ebss, g_pfnVectors;
extern int main(void);

void Reset_Handler(void)
{
    SCB->VTOR = (uintptr_t)&g_pfnVectors;
    __DSB();
    __ISB();
    unsigned *src = &_sidata;
    for (unsigned *dst = &_sdata; dst < &_edata; ) *dst++ = *src++;
    for (unsigned *dst = &_sbss; dst < &_ebss; ) *dst++ = 0;
#ifndef GD_BOOT
    SystemInit();
    // GD vendor SystemInit restores the Boot vector base. Rebind the App
    // before main can start ADC, CAN or the scheduler.
    SCB->VTOR = (uintptr_t)&g_pfnVectors;
    __DSB();
    __ISB();
    if (SCB->VTOR != (uintptr_t)&g_pfnVectors) for (;;) __WFI();
#endif
    main();
    for (;;) __WFI();
}
