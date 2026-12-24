#pragma once
#include <stdbool.h>
#include <stdint.h>
#ifdef GD_ZERO
void gd_zero_adc(uint16_t codes[3]);
void gd_zero_sample(unsigned phase, float a, float b, float c);
#endif
bool gd_sweep_write(unsigned index,uint32_t value);
bool gd_sweep_read(unsigned index,uint32_t *value);
#ifdef GD_ID_DRAG
extern bool gd_drag_sample;
#endif
void gd_sweep_clock(unsigned tick);
bool gd_sweep_queued(void);
bool gd_sweep_cancelled(void);
bool gd_sweep_active(void);
bool gd_sweep_begin(void);
void gd_sweep_end(bool failed);
bool gd_sweep_over(float amps, float raw, float rebuilt);
bool gd_sweep_next(void);

#ifdef GD_SCOPE_A
bool gd_scope_holding(void);
#endif
