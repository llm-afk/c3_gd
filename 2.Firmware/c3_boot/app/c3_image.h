#ifndef C3_IMAGE_H
#define C3_IMAGE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef C3_GD
#include "gd_layout.h"
#else
#define C3_PARAMS_BASE 0x0806A000u
#define C3_RAM_END     0x20030000u
#define C3_PAGE_SIZE     0x2000u
#define C3_BOOT_INFO     0x08000220u
#define C3_REQUEST_BASE  0x08014000u
#define C3_APP_BASE      0x08016000u
#define C3_STAGE_BASE    0x08040000u
#define C3_IMAGE_MAX     0x2A000u
#endif
#define C3_TRAILER_SIZE  39u
#define C3_BOOT_MAGIC    0x31423343u  // C3B1
#define C3_REQUEST_MAGIC 0x31553343u  // C3U1

// 先写前 8 字节，最后一个双字同时提交标记和记录 CRC。
typedef struct {
    uint32_t length;
    uint32_t image_crc;
    uint32_t magic;
    uint32_t record_crc;
} c3_request_t;

uint32_t c3_crc32(const void *data, size_t length);
bool c3_length_valid(uint32_t length);
bool c3_vectors_valid(const uint8_t *data, uint32_t body_length);
// app 必须指向可读取整个 C3_IMAGE_MAX 的运行分区。
bool c3_installed_valid(const uint8_t *app);
bool c3_image_valid(const uint8_t *data, const c3_request_t *request);
bool c3_request_valid(const c3_request_t *request);
c3_request_t c3_request_make(uint32_t length, uint32_t image_crc);

#endif
