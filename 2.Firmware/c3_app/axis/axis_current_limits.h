#pragma once

#ifdef C3_GD
// 2 mOhm, gain 7.5, 3.3 V ADC. Verify headroom on the assembled board.
#ifdef GD_CONSOLE
#define GD_WATCHDOG_MAX_A 108.0f
#define GD_PHASE_TRIP_A 105.0f
#else
#define GD_WATCHDOG_MAX_A 105.0f
#endif
#endif
