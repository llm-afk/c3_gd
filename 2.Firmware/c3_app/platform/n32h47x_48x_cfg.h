#ifndef N32H47X_48X_CFG_H
#define N32H47X_48X_CFG_H

#include "n32h47x_48x.h"
#include <stdint.h>

/* CMSIS priorities. Lower numbers preempt higher numbers. */
#define IRQ_PRIORITY_ADC_DMA   0u
#define IRQ_PRIORITY_RTOS_API  5u
#define IRQ_PRIORITY_FDCAN     IRQ_PRIORITY_RTOS_API
#define IRQ_PRIORITY_RTOS      15u

extern volatile uint16_t analog_adc1[3], analog_adc2[2], analog_adc3[1];
/* Two 32-bit frames per SPI, ordered as received. DMA half/full flags
   identify the completed frame. */
extern volatile uint16_t encoder_main_rx[4], encoder_aux_rx[4];

void Peripherals_Init(void);
/* ADC DMA 中断在快环返回后调用，消费本拍写入的 PWM 比较值。 */
void platform_blanking_update(void);

enum {
    PWM_HALF_PERIOD_TICKS = 5000
};

#endif
