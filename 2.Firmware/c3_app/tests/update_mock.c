#include "sys_update.h"
#include <string.h>

bool mock_boot = true;
bool mock_write_fail;
bool mock_corrupt;
unsigned mock_erased;
static uint8_t slot[C3_IMAGE_MAX];
static c3_request_t marker;

static bool supported(void) { return mock_boot; }
static c3_request_t installed;
static uint32_t installed_length(void) { return installed.length; }
static uint32_t installed_crc(void) { return installed.image_crc; }

#ifdef C3_SIM_BOOT
// Only the desktop simulator models the Boot handoff. No ARM code executes.
#include "sys_update.c"
void mock_boot_tick(void)
{
    if (!sys_update_restart_due() || !c3_image_valid(slot, &marker)) return;
    installed = marker;
    memset(&marker, 0xff, sizeof marker);
    length = received = idle_ticks = 0;
    state = UPDATE_IDLE;
}
#endif

static bool erase(uint32_t address)
{
    if (address % C3_PAGE_SIZE) return false;
    if (address == C3_REQUEST_BASE) memset(&marker, 0xff, sizeof marker);
    else if (address >= C3_STAGE_BASE && address <= C3_STAGE_BASE + C3_IMAGE_MAX - C3_PAGE_SIZE) {
        memset(slot + (address - C3_STAGE_BASE), 0xff, C3_PAGE_SIZE);
        ++mock_erased;
    } else return false;
    return true;
}

static bool write_data(uint32_t address, const uint8_t *data, size_t size)
{
    if (mock_write_fail || (address & 7u) || (size & 7u)) return false;
    if (address == C3_REQUEST_BASE && size == sizeof marker) memcpy(&marker, data, size);
    else if (size <= C3_IMAGE_MAX && address >= C3_STAGE_BASE &&
             address <= C3_STAGE_BASE + C3_IMAGE_MAX - size) {
        uint8_t *out = slot + (address - C3_STAGE_BASE);
        for (size_t i = 0; i < size; ++i) out[i] &= data[i];
        if (mock_corrupt) out[0] ^= 1;
    } else return false;
    return true;
}

const update_port_t update_port = {
    supported, slot, &marker, erase, write_data, installed_length, installed_crc,
};
