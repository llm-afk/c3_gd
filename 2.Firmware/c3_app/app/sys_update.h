#pragma once

#include "c3_image.h"

enum { UPDATE_BEGIN = 1, UPDATE_BLOCK, UPDATE_COMMIT, UPDATE_ABORT };
enum { UPDATE_IDLE, UPDATE_RECEIVING, UPDATE_RESTART };
enum { UPDATE_BLOCK_SIZE = 56 };

typedef struct {
    bool (*supported)(void);
    const uint8_t *stage;
    const c3_request_t *request;
    bool (*erase)(uint32_t address);
    bool (*write)(uint32_t address, const uint8_t *data, size_t size);
    uint32_t (*image_length)(void);
    uint32_t (*image_crc)(void);
} update_port_t;

extern const update_port_t update_port;

// CAN 任务只提交和接收结果。主任务分配失能窗口，存储任务执行擦写。
bool sys_update_submit(unsigned command, uint32_t value, const uint8_t *data);
bool sys_update_result(bool *success, uint32_t *received);
unsigned sys_update_state(void);
bool sys_update_restart_due(void);
bool sys_update_queued(void);
void sys_update_tick(void);
bool sys_update_mc_active(void);
bool sys_update_mc_submit(unsigned command, const uint8_t *data);
bool sys_update_preparing(void);
void sys_update_prepared(bool ok);
void sys_update_work(bool allowed);
