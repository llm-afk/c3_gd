#pragma once
#include "gd32c10x.h"
#include "gd_layout.h"
#include <string.h>
#include <stdbool.h>

static inline bool gd_range(uint32_t addr, size_t size, uint32_t start, uint32_t end)
{
    return size && addr >= start && addr < end && size <= end - addr;
}
static inline void gd_begin(void)
{
    fmc_unlock();
    fmc_flag_clear(FMC_FLAG_END | FMC_FLAG_WPERR | FMC_FLAG_PGAERR | FMC_FLAG_PGERR);
}
#if defined(GD_CONSOLE) && defined(__arm__)
bool gd_flash_pause(void);
bool gd_flash_resume(bool ok);
#else
static inline bool gd_flash_pause(void) { return true; }
static inline bool gd_flash_resume(bool ok) { return ok; }
#endif
static inline bool gd_erase(uint32_t addr)
{
    if (addr % C3_PAGE_SIZE || !gd_range(addr, C3_PAGE_SIZE, C3_REQUEST_BASE, 0x08020000u)) return false;
    if (!gd_flash_pause()) return false;
    gd_begin();
    const bool ok = fmc_page_erase(addr) == FMC_READY;
    fmc_lock();
    return gd_flash_resume(ok);
}
static inline bool gd_write(uint32_t addr, const uint8_t *src, size_t len)
{
    if ((addr | len) & 7u || !gd_range(addr, len, C3_REQUEST_BASE, 0x08020000u)) return false;
    if (!gd_flash_pause()) return false;
    gd_begin();
    fmc_program_width_set(FMC_PROG_W_32B);
    size_t offset = 0;
    for (; offset < len; offset += 4) {
        uint32_t word;
        memcpy(&word, src + offset, 4);
        if (word != UINT32_MAX && fmc_word_program(addr + offset, word) != FMC_READY) break;
    }
    fmc_lock();
    return gd_flash_resume(offset == len && memcmp((const void *)addr, src, len) == 0);
}
