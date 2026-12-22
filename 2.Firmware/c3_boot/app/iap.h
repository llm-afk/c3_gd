#ifndef IAP_H
#define IAP_H

#include "c3_image.h"

typedef enum {
    IAP_START, IAP_INSTALLED, IAP_NO_APP, IAP_BAD_IMAGE, IAP_WRITE_FAILED
} iap_result_t;

// Flash 操作仅允许指向运行区或专用请求页，暂存镜像在整个搬运期间只读。
bool iap_erase_page(uint32_t address);
bool iap_program(uint32_t address, const uint8_t *src, size_t length);
iap_result_t iap_prepare(const uint8_t *app, const uint8_t *stage, const c3_request_t *request);

#endif
