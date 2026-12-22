#include "iap.h"
#include <string.h>

// 此时首个双字仍为擦除态。仅在其余字节完全匹配后写入栈顶和复位向量。
static bool copy_bytes(uint32_t address, const uint8_t *source, uint32_t length)
{
    const uint32_t aligned = length & ~7u;
    if (aligned && !iap_program(address, source, aligned)) return false;
    if (length == aligned) return true;

    uint8_t tail[8];
    memset(tail, 0xff, sizeof tail);
    memcpy(tail, source + aligned, length - aligned);
    return iap_program(address + aligned, tail, sizeof tail);
}

static bool install(const uint8_t *app, const uint8_t *stage, uint32_t length)
{
    const uint32_t first = length < C3_PAGE_SIZE ? length : C3_PAGE_SIZE;
    if (!iap_erase_page(C3_APP_BASE)) return false;

    for (uint32_t offset = C3_PAGE_SIZE; offset < length; offset += C3_PAGE_SIZE) {
        const uint32_t left = length - offset;
        const uint32_t size = left < C3_PAGE_SIZE ? left : C3_PAGE_SIZE;
        const uint32_t address = C3_APP_BASE + offset;

        if (memcmp(app + offset, stage + offset, size) == 0) continue;
        if (!iap_erase_page(address) || !copy_bytes(address, stage + offset, size) ||
            memcmp(app + offset, stage + offset, size) != 0) return false;
    }

    if (!copy_bytes(C3_APP_BASE + 8, stage + 8, first - 8) ||
        memcmp(app + 8, stage + 8, length - 8) != 0) return false;
    return iap_program(C3_APP_BASE, stage, 8);
}

iap_result_t iap_prepare(const uint8_t *app, const uint8_t *stage, const c3_request_t *request)
{
    if (!c3_request_valid(request))
        return c3_installed_valid(app) ? IAP_START : IAP_NO_APP;

    // 断电发生在写完向量、清理请求之前时，不重复擦写运行区。
    if (!c3_image_valid(app, request)) {
        if (!c3_image_valid(stage, request)) return IAP_BAD_IMAGE;
        if (!install(app, stage, request->length) || !c3_image_valid(app, request))
            return IAP_WRITE_FAILED;
    }

    // 清除提交记录也必须回读，避免带着残留升级请求进入 App。
    if (!iap_erase_page(C3_REQUEST_BASE)) return IAP_WRITE_FAILED;
    const c3_request_t erased = {UINT32_MAX, UINT32_MAX, UINT32_MAX, UINT32_MAX};
    if (memcmp(request, &erased, sizeof erased)) return IAP_WRITE_FAILED;
    return IAP_INSTALLED;
}
