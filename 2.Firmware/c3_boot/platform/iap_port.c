#include "iap.h"
#include "n32h47x_48x_flash.h"
#include <string.h>

bool iap_erase_page(uint32_t address)
{
    if (address < C3_REQUEST_BASE || address >= C3_STAGE_BASE || address % C3_PAGE_SIZE)
        return false;
    FLASH_Unlock();
    const bool ok = FLASH_EraseOnePage(address) == FLASH_EOP;
    FLASH_Lock();
    return ok;
}

bool iap_program(uint32_t address, const uint8_t *src, size_t length)
{
    if (address < C3_APP_BASE || address >= C3_STAGE_BASE || length > C3_STAGE_BASE - address ||
        (address & 7u) || (length & 7u)) return false;

    FLASH_Unlock();
    size_t offset = 0;
    for (; offset < length; offset += 8) {
        uint32_t words[2];
        memcpy(words, src + offset, 8);
        if (words[0] == UINT32_MAX && words[1] == UINT32_MAX) continue;
        if (FLASH_ProgramdoubleWord(address + offset, words[0], words[1]) != FLASH_EOP) break;
    }
    FLASH_Lock();
    return offset == length;
}
