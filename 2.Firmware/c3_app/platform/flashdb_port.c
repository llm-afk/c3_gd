#include <fal.h>
#include "sys_params.h"
#include "n32h47x_48x_flash.h"
#include <string.h>

static int flash_read(long offset, uint8_t *buf, size_t size)
{
    memcpy(buf, (const void *)(uintptr_t)(FLASH_BASE + offset), size);
    return (int)size;
}

static bool write_allowed(long offset, size_t size)
{
    if (offset < 0 || !size) return false;
    const size_t start = (size_t)offset;
    if (start >= PARAMS_OFFSET && start < PARAMS_OFFSET + PARAMS_SIZE)
        return size <= PARAMS_OFFSET + PARAMS_SIZE - start && sys_params_write_allowed();
    return false;
}

static int flash_write(long offset, const uint8_t *buf, size_t size)
{
    uint32_t words[2];
    if (size % sizeof(words) || !write_allowed(offset, size)) return -1;
    uint32_t addr = FLASH_BASE + offset;
    size_t done = 0;
    FLASH_Unlock();
    while (done < size) {
        memcpy(words, buf + done, sizeof(words));
        if (FLASH_ProgramdoubleWord(addr + done, words[0], words[1]) != FLASH_EOP) break;
        done += sizeof(words);
    }
    FLASH_Lock();
    return done == size ? (int)size : -1;
}

static int flash_erase(long offset, size_t size)
{
    if (offset % FLASH_PAGE_SIZE || size % FLASH_PAGE_SIZE || !write_allowed(offset, size)) return -1;
    size_t done = 0;
    FLASH_Unlock();
    while (done < size && FLASH_EraseOnePage(FLASH_BASE + offset + done) == FLASH_EOP)
        done += FLASH_PAGE_SIZE;
    FLASH_Lock();
    return done == size ? (int)size : -1;
}

const struct fal_flash_dev internal_flash = {
    .name = "n32flash", .addr = FLASH_BASE, .len = FLASH_SIZE,
    .blk_size = FLASH_PAGE_SIZE, .ops = { NULL, flash_read, flash_write, flash_erase },
    .write_gran = 64
};
