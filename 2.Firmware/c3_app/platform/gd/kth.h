#pragma once
#include <stdint.h>
#include <stdbool.h>

// Temporary B/C acquisition. Keep the A slot and ABI for dual calibration.
#ifndef GD_KTH_ENABLE_A
#define GD_KTH_ENABLE_A 0
#endif
enum { KTH_A, KTH_B, KTH_C, KTH_COUNT };
enum { KTH_YZ = 3, KTH_XZ = 5, KTH_XY = 6, KTH_4Z = 8 };
typedef enum { KTH_OK, KTH_TIMEOUT, KTH_HEADER, KTH_CRC, KTH_VERIFY, KTH_DISABLED } kth_status_t;

typedef struct {
    uint32_t good, timeout, header_errors, crc_errors;
    uint32_t start_cycles, last_good_cycles;
    uint16_t raw;
    uint8_t status, axis, config_status;
} kth_channel_t;

typedef struct {
    uint32_t sequence;
    uint8_t valid, usable; // fresh vs fresh or held for just one period
    kth_channel_t channel[KTH_COUNT];
} kth_sample_t;

// One owner. Register access is only allowed before starting the sampling timer.
bool kth_transfer(unsigned channel, uint32_t tx, uint32_t *rx);
uint32_t kth_cycles(void);
kth_status_t kth_angle(uint32_t frame, uint16_t *angle);
kth_status_t kth_read_reg(unsigned ch, uint8_t reg, uint8_t *value);
kth_status_t kth_configure(unsigned ch, uint8_t axis);
// 0 leaves the installed magnetic plane untouched. No MTP writes.
#ifndef GD_KTH_A_AXIS
#define GD_KTH_A_AXIS 0
#endif
#ifndef GD_KTH_B_AXIS
#define GD_KTH_B_AXIS KTH_4Z
#endif
kth_status_t kth_setup_axis(unsigned i, uint8_t plane, uint8_t *actual);
void kth_decode(kth_sample_t *s, const volatile uint16_t words[][2], const uint32_t *start, unsigned received);
void kth_dma_init(void);
void kth_dma_take(kth_sample_t *sample);
void kth_dma_abort(void);
void kth_bus_init(void);
#ifdef GD_KTH_RTT
bool kth_read_bc_parallel(uint32_t *b,uint32_t *c);
#endif
