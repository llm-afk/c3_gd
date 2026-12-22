#include "iap.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#define BASE 0x08000000u
#define FLASH(addr) (flash + (addr - BASE))
#ifdef C3_GD
static _Alignas(8) uint8_t flash[128u * 1024u];
#else
static _Alignas(8) uint8_t flash[512u * 1024u];
#endif
static uint8_t *const app = FLASH(C3_APP_BASE);
static uint8_t *const stage = FLASH(C3_STAGE_BASE);
static c3_request_t *const request = (c3_request_t *)FLASH(C3_REQUEST_BASE);
static unsigned operation, fail_at;
static bool damage, erase_missed;
static uint32_t last_program;

bool iap_erase_page(uint32_t addr)
{
    assert(addr >= C3_REQUEST_BASE && addr < C3_STAGE_BASE && !(addr % C3_PAGE_SIZE));
    if (++operation == fail_at) {
        memset(FLASH(addr), 0xff, C3_PAGE_SIZE/2);
        return false;
    }
    if (erase_missed && addr == C3_REQUEST_BASE) return true;
    memset(FLASH(addr), 0xff, C3_PAGE_SIZE);
    return true;
}

bool iap_program(uint32_t addr, const uint8_t *src, size_t size)
{
    assert(addr >= C3_APP_BASE && addr < C3_STAGE_BASE && size <= C3_STAGE_BASE - addr);
    assert(!(addr & 7u) && !(size & 7u));
    for (unsigned n = 0; n < size; n += 8) {
        uint8_t *dest = FLASH(addr + n);
        for (unsigned i = 0; i < 8; ++i) assert(dest[i] == 0xff);
        if (++operation == fail_at) {
            memcpy(dest, src + n, 4);
            return false;
        }
        memcpy(dest, src + n, 8);
        if (damage && addr + n == C3_APP_BASE + 32) dest[0] ^= 1u;
        last_program = addr + n;
    }
    return true;
}

static void put32(uint8_t *dst, uint32_t value)
{
    memcpy(dst, &value, 4);
}

static void reset(uint32_t size)
{
    memset(flash, 0x5a, sizeof flash);
    put32(app, C3_RAM_END);
    put32(app + 4, C3_APP_BASE + 9);
    for (uint32_t i = 0; i < size; ++i) stage[i] = (uint8_t)(i * 37u + (i >> 12));
    put32(stage, C3_RAM_END);
    put32(stage + 4, C3_APP_BASE + 9);
    memcpy(stage + size-12, "C3APP001", 8);
    uint32_t crc = c3_crc32(stage, size-4);
    put32(stage + size-4, crc);
    *request = c3_request_make(size, crc);
    operation = fail_at = last_program = 0;
    damage = false;
}

static void verify(uint32_t size)
{
    assert(memcmp(app, stage, size) == 0);
    assert(!c3_request_valid(request));
    assert(flash[0] == 0x5a && flash[C3_REQUEST_BASE - BASE - 1] == 0x5a);
    for (unsigned i=C3_PARAMS_BASE-BASE; i<sizeof flash; ++i) assert(flash[i]==0x5a);
    const unsigned before = operation;
    assert(iap_prepare(app, stage, request) == IAP_START);
    assert(before == operation);
}

static unsigned install(uint32_t size)
{
    reset(size);
    assert(iap_prepare(app, stage, request) == IAP_INSTALLED);
    assert(last_program == C3_APP_BASE);
    for (unsigned i = size; i % 8; ++i) assert(app[i] == 0xff);
    verify(size);
    return operation;
}

static void power_cut(uint32_t size, unsigned point)
{
    reset(size);
    fail_at = point;
    assert(iap_prepare(app, stage, request) == IAP_WRITE_FAILED);
    assert(operation == point);
    fail_at = 0;
    iap_result_t result = iap_prepare(app, stage, request);
    assert(result == IAP_INSTALLED || result == IAP_START);
    verify(size);
}

// Exercise the exact image and commit record produced by the App simulator.
static void packaged_recovery(unsigned n)
{
    static uint8_t image[C3_IMAGE_MAX], old[128];
    memcpy(image, stage, n);
    const c3_request_t committed = *request;
    reset(sizeof old);
    memcpy(old, stage, sizeof old);
    assert(!memcmp(old + sizeof old - 12, "C3APP001", 8));
    unsigned sites = 0;
    // Partial reception, fully staged without COMMIT, and torn request writes.
    for (unsigned k = 0; k < 18; ++k) {
        reset(sizeof old);
        memcpy(app, old, sizeof old);
        memset(stage, 0xff, C3_IMAGE_MAX);
        memcpy(stage, image, k==0 ? 56 : k==1 ? n/2 : n);
        memset(request, 0xff, sizeof *request);
        if (k>=2) memcpy(request, &committed, k-2);
        if (c3_request_valid(request)) {
            // A missing trailing byte may already equal the erased value.
            assert(iap_prepare(app, stage, request)==IAP_INSTALLED);
            verify(n);
        } else {
            assert(iap_prepare(app, stage, request)==IAP_START && !operation);
            assert(!memcmp(app, old, sizeof old));
        }
        memcpy(stage, image, n);
        *request = committed;
        assert(iap_prepare(app, stage, request)==IAP_INSTALLED);
        verify(n);
    }
    for (unsigned point = 0; ; ++point) {
        reset(sizeof old);
        memcpy(app, old, sizeof old);
        memcpy(stage, image, n);
        *request = committed;
        fail_at = point;
        if (point) {
            assert(iap_prepare(app, stage, request)==IAP_WRITE_FAILED);
            assert(operation==point);
            fail_at=0;
        }
        const iap_result_t result=iap_prepare(app, stage, request);
        assert(result==IAP_INSTALLED || result==IAP_START);
        if (!point) sites=operation;
        verify(n);
        assert(!memcmp(app,image,n));
        *request=committed;
        assert(iap_prepare(app, stage, request)==IAP_INSTALLED);
        verify(n);
        if (point==sites) break;
    }
    printf("PASS packaged image: 18 pre-commit cuts, complete commit, %u Boot cut sites and replay\n",sites);
}

int main(int argc, char **argv)
{
    assert(c3_crc32("123456789", 9) == 0xcbf43926u);
    assert(!c3_length_valid(48) && !c3_length_valid(UINT32_MAX));
    reset(100);
    // 未提交的暂存包不得启动。直接烧录也必须具备完整包尾。
    request->record_crc ^= 1;
    assert(iap_prepare(app, stage, request) == IAP_NO_APP && !operation);
    memcpy(app, stage, 100);
    assert(iap_prepare(app, stage, request) == IAP_START && !operation);
    app[32] ^= 1;
    assert(iap_prepare(app, stage, request) == IAP_NO_APP && !operation);
    app[32] ^= 1;
    app[99] ^= 1;
    assert(iap_prepare(app, stage, request) == IAP_NO_APP && !operation);
    app[99] ^= 1;
    memcpy(app + 46, "C3APP001", 8);
    put32(app + 96, c3_crc32(app, 96));
    assert(iap_prepare(app, stage, request) == IAP_START && !operation);
    put32(app, 0xffffffffu);
    assert(iap_prepare(app, stage, request) == IAP_NO_APP && !operation);
    reset(100);
    memset(stage+88, 0, 8);
    uint32_t other_crc=c3_crc32(stage,96);
    put32(stage+96,other_crc);
    *request=c3_request_make(100,other_crc);
    assert(iap_prepare(app, stage, request)==IAP_BAD_IMAGE && !operation);
    reset(100);
    stage[24] ^= 1;
    assert(iap_prepare(app, stage, request) == IAP_BAD_IMAGE && !operation);
    reset(100);
    put32(stage + 4, C3_APP_BASE + 61);
    assert(!c3_vectors_valid(stage, 61));
    put32(stage + 4, C3_APP_BASE + 8);
    assert(!c3_vectors_valid(stage, 61));
    reset(100);
    damage = true;
    assert(iap_prepare(app, stage, request)==IAP_WRITE_FAILED && last_program!=C3_APP_BASE);
    damage = false;
    assert(iap_prepare(app, stage, request)==IAP_INSTALLED);
    verify(100);
    reset(100);
    memcpy(app, stage, 100);
    assert(iap_prepare(app, stage, request)==IAP_INSTALLED && operation==1 && !last_program);
    verify(100);

    reset(100);
    erase_missed = true;
    assert(iap_prepare(app, stage, request) == IAP_WRITE_FAILED);
    assert(c3_request_valid(request) && c3_image_valid(app, request));
    erase_missed = false;
    const unsigned before = operation;
    assert(iap_prepare(app, stage, request) == IAP_INSTALLED && operation == before + 1);
    verify(100);
    puts("PASS boot-time payload CRC, invalid request, missed erase and restart without recopy");

    for (uint32_t size=49; size <= 64; ++size) install(size);
    for (uint32_t size=C3_PAGE_SIZE-7; size <= C3_PAGE_SIZE+8; ++size) install(size);
    const uint32_t size = C3_PAGE_SIZE+45;
    const unsigned count = install(size);
    for (unsigned i=1; i<=count; ++i) power_cut(size, i);
    const unsigned full = install(C3_IMAGE_MAX);
    for (unsigned i=1; i<=full; i+=1024) power_cut(C3_IMAGE_MAX, i);
    power_cut(C3_IMAGE_MAX, full-1);
    power_cut(C3_IMAGE_MAX, full);
    printf("PASS Boot request CRC, vector-last, readback, %u interruption sites, full %u KiB\n", count, (unsigned)C3_IMAGE_MAX/1024);

    assert(argc>=1 && argc<=3);
    if (argc >= 2) {
        reset(100);
        FILE *file = fopen(argv[1], "rb");
        assert(file);
        size_t n = fread(stage, 1, C3_IMAGE_MAX, file);
        assert(fgetc(file) == EOF && n>=49 && fclose(file)==0);
        uint32_t crc;
        memcpy(&crc, stage + n - 4, 4);
        if (argc==3) {
            FILE *record=fopen(argv[2],"rb");
            assert(record && fread(request,1,sizeof *request,record)==sizeof *request);
            assert(fgetc(record)==EOF && fclose(record)==0);
            assert(request->length==n && request->image_crc==crc);
        } else {
            *request = c3_request_make(n, crc);
        }
        assert(c3_image_valid(stage, request));
        if (getenv("C3_POWER_SWEEP")) packaged_recovery((unsigned)n);
        else {
            assert(iap_prepare(app, stage, request)==IAP_INSTALLED);
            verify(n);
        }

        printf("PASS packaged App %u bytes, CRC 0x%08x\n", (unsigned)n, (unsigned)crc);
    }
}
