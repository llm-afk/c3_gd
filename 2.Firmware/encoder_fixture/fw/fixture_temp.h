#pragma once
#include <stdbool.h>
#include <stdint.h>
// Only an open input from the first scan is optional. A later disconnect trips.
extern volatile bool fixture_motor_seen;
static inline bool fixture_motor_open(unsigned raw) { return raw>=4000u && raw<=4095u; }
static inline bool fixture_motor_input(unsigned raw) {
    return (raw>462 && raw<2700) || (!fixture_motor_seen && fixture_motor_open(raw));
}
bool fixture_motor_absent(void);
