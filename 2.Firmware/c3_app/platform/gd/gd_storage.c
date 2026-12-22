#include <fal.h>
#include "sys_params.h"
#include "gd_flash.h"

static bool valid(long offset, size_t n)
{
    return offset >= (long)PARAMS_OFFSET && offset < (long)FLASH_SIZE && n && n <= FLASH_SIZE-offset;
}
static int read_data(long offset, uint8_t *p, size_t n)
{
    if (!valid(offset, n)) return -1;
    memcpy(p, (const void *)(FLASH_BASE + offset), n);
    return n;
}
static int write_data(long offset, const uint8_t *p, size_t n)
{
    if (!valid(offset, n) || !sys_params_write_allowed()) return -1;
    return gd_write(FLASH_BASE + offset, p, n) ? (int)n : -1;
}
static int erase(long offset, size_t n)
{
    if (!valid(offset, n) || n % C3_PAGE_SIZE || !sys_params_write_allowed()) return -1;
    for (size_t i=0; i<n; i+=C3_PAGE_SIZE)
        if (!gd_erase(FLASH_BASE + offset + i)) return -1;
    return n;
}
const struct fal_flash_dev internal_flash = {
    .name = FAL_DEVICE_NAME, .addr = FLASH_BASE, .len = FLASH_SIZE,
    .blk_size = C3_PAGE_SIZE, .ops = { NULL, read_data, write_data, erase },
    .write_gran = 64
};
