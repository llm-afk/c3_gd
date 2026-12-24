#pragma once
#include <stdbool.h>
#include <stdint.h>
#ifdef FIXTURE_EXTERNAL_254D
#define FIXTURE_EXTERNAL 1
// Dedicated fixture: external winding trip, unused motor ADC pulled high.
static inline bool fixture_motor_input(unsigned raw) {
    const volatile uint32_t *uid=(const volatile uint32_t *)0x1FFFF7E8u;
    return raw>=4000 && raw<=4095 && uid[0]==0x36534D25u &&
           uid[1]==0x04513648u && uid[2]==0x42334854u;
}
#else
#define FIXTURE_EXTERNAL 0
static inline bool fixture_motor_input(unsigned raw) {return raw>462 && raw<2700;}
#endif
