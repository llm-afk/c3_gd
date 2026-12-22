#ifdef C3_GD
#include "gd32c10x.h"
#else
#include "n32h47x_48x.h"
#endif
#include "iap.h"

__attribute__((section(".boot_info"), used))
const uint32_t boot_info[] = {C3_BOOT_MAGIC, C3_REQUEST_BASE, C3_STAGE_BASE, C3_IMAGE_MAX};

volatile iap_result_t boot_result;

static void start_app(void)
{
    const uint32_t *vectors = (const uint32_t *)C3_APP_BASE;
    SCB->VTOR = C3_APP_BASE;
    __DSB();
    __ISB();
    __asm volatile ("msr msp, %0\n"
                    "bx %1" : : "r" (vectors[0]), "r" (vectors[1]) : "memory");
    __builtin_unreachable();
}

int main(void)
{
    boot_result = iap_prepare((const uint8_t *)C3_APP_BASE, (const uint8_t *)C3_STAGE_BASE,
                              (const c3_request_t *)C3_REQUEST_BASE);
    if (boot_result == IAP_START || boot_result == IAP_INSTALLED) start_app();

    // 已提交但校验失败时保持在 Boot，不执行可能中断过的 App。
    for (;;) __WFI();
}
