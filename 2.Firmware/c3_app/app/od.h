#ifndef OD_H
#define OD_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define OD_CONTROL 0x2002u
#define OD_NODE_ID 0x2040u

enum { OD_STATUS = 0x2100, OD_ZERO, OD_CALIB, OD_IDENT, OD_SAVE, OD_PHASE };

#define ATTR_R      0x01
#define ATTR_W      0x02
#define ATTR_RW     (ATTR_R | ATTR_W)
#define ATTR_PARAM    0x04
#define ATTR_RAM    0x08

typedef struct {
    uint16_t index;
    uint8_t datasize;
    uint8_t attribute;
    void *obj;
    bool (*update_func)(uint8_t *data);
} OD_entry_t;

extern const OD_entry_t ODList[];
extern const size_t ODObjsCount;

enum { OD_STATUS_BYTES = 32 };
void od_pack_status(uint8_t data[OD_STATUS_BYTES]);
// True only for a successful write requiring a deferred Flash ACK.
bool od_exchange(uint8_t frame[8]);
uint8_t OD_read(uint16_t idx, uint8_t *data);
uint8_t od_write(uint16_t idx, uint8_t *data, uint8_t size);

#endif
