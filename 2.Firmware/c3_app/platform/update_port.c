#include "sys_update.h"
#include "sys_params.h"
#include "fal_cfg.h"
#include "n32h47x_48x_flash.h"
#include <string.h>

_Static_assert(C3_STAGE_BASE + C3_IMAGE_MAX == 0x08000000u + PARAMS_OFFSET, "stage layout");
_Static_assert(C3_PAGE_SIZE == FLASH_PAGE_SIZE, "erase alignment");

static bool supported(void)
{
    const volatile uint32_t *info = (const volatile uint32_t *)C3_BOOT_INFO;
    return info[0] == C3_BOOT_MAGIC && info[1] == C3_REQUEST_BASE &&
           info[2] == C3_STAGE_BASE && info[3] == C3_IMAGE_MAX;
}

static bool allow(uint32_t address, size_t size)
{
    const bool request = address == C3_REQUEST_BASE && (size == C3_PAGE_SIZE || size == sizeof(c3_request_t));
    const bool stage = address >= C3_STAGE_BASE && address < C3_STAGE_BASE + C3_IMAGE_MAX &&
                       size <= C3_STAGE_BASE + C3_IMAGE_MAX - address;
    return (request || stage) && sys_update_queued() && sys_params_write_allowed();
}

static bool erase(uint32_t address)
{
    if (address % C3_PAGE_SIZE || !allow(address, C3_PAGE_SIZE)) return false;
    FLASH_Unlock();
    const bool ok = FLASH_EraseOnePage(address) == FLASH_EOP;
    FLASH_Lock();
    return ok;
}

static bool write_data(uint32_t address, const uint8_t *data, size_t size)
{
    if ((address & 7u) || (size & 7u) || !allow(address, size)) return false;
    FLASH_Unlock();
    size_t offset = 0;
    for (; offset < size; offset += 8) {
        uint32_t words[2];
        memcpy(words, data + offset, 8);
        if (words[0] == UINT32_MAX && words[1] == UINT32_MAX) continue;
        if (FLASH_ProgramdoubleWord(address + offset, words[0], words[1]) != FLASH_EOP) break;
    }
    FLASH_Lock();
    return offset == size;
}

extern const uint8_t __image_end[];

static uint32_t image_length(void)
{
    return (uintptr_t)__image_end - C3_APP_BASE + C3_TRAILER_SIZE;
}

static uint32_t image_crc(void)
{
    uint32_t value;
    memcpy(&value, __image_end + C3_TRAILER_SIZE - sizeof value, sizeof value);
    return value;
}

const update_port_t update_port = {
    .supported = supported,
    .stage = (const uint8_t *)C3_STAGE_BASE,
    .request = (const c3_request_t *)C3_REQUEST_BASE,
    .erase = erase,
    .write = write_data,
    .image_length = image_length,
    .image_crc = image_crc,
};
