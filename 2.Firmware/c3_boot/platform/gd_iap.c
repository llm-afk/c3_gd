#include "iap.h"
#include "gd_flash.h"

bool iap_erase_page(uint32_t address)
{
    return gd_range(address, C3_PAGE_SIZE, C3_REQUEST_BASE, C3_STAGE_BASE) && gd_erase(address);
}
bool iap_program(uint32_t address, const uint8_t *src, size_t length)
{
    return gd_range(address, length, C3_APP_BASE, C3_STAGE_BASE) && gd_write(address, src, length);
}
