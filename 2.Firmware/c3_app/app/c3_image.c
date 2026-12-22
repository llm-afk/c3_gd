#include "c3_image.h"
#include <string.h>

_Static_assert(sizeof(c3_request_t) == 16, "request must fit two double words");
_Static_assert(C3_REQUEST_BASE + C3_PAGE_SIZE == C3_APP_BASE, "request layout");
_Static_assert(C3_APP_BASE + C3_IMAGE_MAX == C3_STAGE_BASE, "app layout");
_Static_assert(C3_STAGE_BASE + C3_IMAGE_MAX == C3_PARAMS_BASE, "parameter partition");

// 与 package_bin.py 的 zlib.crc32 一致。
static uint32_t crc_byte(uint32_t crc, uint8_t value)
{
    crc ^= value;
    for (unsigned bit = 0; bit < 8; ++bit)
        crc = (crc >> 1) ^ ((crc & 1u) ? 0xEDB88320u : 0u);
    return crc;
}

static uint32_t crc_extend(uint32_t seed, const void *data, size_t length)
{
    const uint8_t *p = data;
    uint32_t crc = ~seed;
    for (size_t i = 0; i < length; ++i) crc = crc_byte(crc, p[i]);
    return ~crc;
}

uint32_t c3_crc32(const void *data, size_t length)
{
    return crc_extend(0, data, length);
}

#ifdef FDB_EXTERNAL_CRC32
uint32_t fdb_calc_crc32(uint32_t seed, const void *data, size_t length)
{
    return crc_extend(seed, data, length);
}
#endif

bool c3_length_valid(uint32_t length)
{
    return length >= 10u + C3_TRAILER_SIZE && length <= C3_IMAGE_MAX;
}

bool c3_vectors_valid(const uint8_t *data, uint32_t body_length)
{
    uint32_t stack, reset;
    if (!data || body_length < 10 || body_length > C3_IMAGE_MAX) return false;
    memcpy(&stack, data, 4);
    memcpy(&reset, data + 4, 4);

    return stack > 0x20000000u && stack <= C3_RAM_END && !(stack & 7u) &&
           (reset & 1u) && reset >= C3_APP_BASE + 9u &&
           (reset & ~1u) <= C3_APP_BASE + body_length - 2u;
}

bool c3_request_valid(const c3_request_t *request)
{
    return request && request->magic == C3_REQUEST_MAGIC && c3_length_valid(request->length) &&
           request->record_crc == c3_crc32(request, offsetof(c3_request_t, record_crc));
}

c3_request_t c3_request_make(uint32_t length, uint32_t image_crc)
{
    c3_request_t request = {length, image_crc, C3_REQUEST_MAGIC, 0};
    request.record_crc = c3_crc32(&request, offsetof(c3_request_t, record_crc));
    return request;
}

static const uint8_t app_tag[] = {'C','3','A','P','P','0','0','1'};

// 请求擦除后，运行区长度由打包尾确定。逐字节累计 CRC，遇到正文中的同名字符串也只扫描一遍。
bool c3_installed_valid(const uint8_t *app)
{
    if (!c3_vectors_valid(app, C3_IMAGE_MAX)) return false;
    uint32_t crc = UINT32_MAX;
    for (uint32_t n = 0; n < C3_IMAGE_MAX - 4u; ++n) {
        crc = crc_byte(crc, app[n]);
        const uint32_t length = n + 1u + 4u;
        if (app[n] != app_tag[7] || !c3_length_valid(length) ||
            memcmp(app + n - 7u, app_tag, sizeof app_tag)) continue;
        uint32_t stored;
        memcpy(&stored, app + n + 1u, sizeof stored);
        if (stored == ~crc && c3_vectors_valid(app, length - C3_TRAILER_SIZE)) return true;
    }
    return false;
}

bool c3_image_valid(const uint8_t *data, const c3_request_t *request)
{
    if (!c3_request_valid(request) ||
        !c3_vectors_valid(data, request->length - C3_TRAILER_SIZE)) return false;

    const uint32_t count = request->length - sizeof(uint32_t);
    uint32_t stored;
    memcpy(&stored, data + count, sizeof stored);
    return !memcmp(data + count - 8, app_tag, sizeof app_tag) && stored == request->image_crc &&
           c3_crc32(data, count) == stored;
}
