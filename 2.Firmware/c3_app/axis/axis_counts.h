#pragma once
#include <stdint.h>
#include <stdbool.h>

#ifdef C3_GD

// period = q * 65536, q fits 16 bits. Compare fractional turns first,
// then divide the 48-bit whole-turn distance in two base-65536 steps.
static inline bool axis_same_position(int64_t x, int64_t y, int64_t period)
{
    if ((uint16_t)x != (uint16_t)y) return false;
    uint64_t dist = x >= y ? (uint64_t)x - (uint64_t)y : (uint64_t)y - (uint64_t)x;
    uint32_t q = (uint32_t)((uint64_t)period >> 16);
    uint32_t upper = (uint32_t)(dist >> 32) % q;
    return ((upper << 16) | (uint16_t)(dist >> 16)) % q == 0;
}

// Cortex-M4F converts 32 bits natively. For wider counts keep the leading
// 32 bits and fold all discarded bits into the sticky bit for one rounding.
static inline float axis_count_float(int64_t value)
{
    if ((int32_t)value == value) return (float)(int32_t)value;
    uint64_t mag = value<0 ? 0u-(uint64_t)value : (uint64_t)value;
    unsigned upper = (uint32_t)(mag>>32);
    if (!upper) return value<0 ? -(float)(uint32_t)mag : (float)(uint32_t)mag;
    unsigned shift = 32u - __builtin_clz(upper);
    uint32_t top = (uint32_t)(mag>>shift) | ((mag << (64u-shift)) != 0);
    float scale = shift == 32 ? 0x1p32f : (float)(1u<<shift);
    return (float)top * (value<0 ? -scale : scale);
}

#else
static inline float axis_count_float(int64_t value) { return (float)value; }
static inline bool axis_same_position(int64_t x, int64_t y, int64_t period)
{
    return (x-y)%period == 0;
}
#endif
