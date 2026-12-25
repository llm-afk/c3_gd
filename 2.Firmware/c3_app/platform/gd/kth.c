#include "kth.h"

static uint8_t crc_byte(uint8_t crc, uint8_t value)
{
    crc ^= value;
    for (unsigned i = 0; i < 8; ++i)
        crc = (uint8_t)((crc << 1) ^ ((crc & 0x80u) ? 7u : 0u));
    return crc;
}

kth_status_t kth_angle(uint32_t frame, uint16_t *angle)
{
    if (frame >> 24) return KTH_HEADER;
    uint8_t crc = crc_byte(crc_byte(0, frame >> 16), frame >> 8);
    if ((crc ^ 0x55u) != (uint8_t)frame) return KTH_CRC;
    *angle = (uint16_t)(frame >> 8);
    return KTH_OK;
}

kth_status_t kth_read_reg(unsigned ch, uint8_t reg, uint8_t *value)
{
    uint32_t rx;
    // Only retry a stale header on startup register reads, never replay writes.
    for (unsigned attempt=0; ; ++attempt) {
        if (!kth_transfer(ch, 0x11000000u | ((uint32_t)reg << 16), &rx)) return KTH_TIMEOUT;
        if (!(rx >> 16)) break;
        if (attempt==2) return KTH_HEADER;
    }
    if ((crc_byte(0, rx >> 8) ^ 0x55u) != (uint8_t)rx) return KTH_CRC;
    *value = (uint8_t)(rx >> 8);
    return KTH_OK;
}

// Only RAM registers. No MTP command is issued. Always attempt to re-lock.
kth_status_t kth_configure(unsigned ch, uint8_t axis)
{
    if (axis != KTH_4Z && axis != KTH_XY && axis != KTH_XZ && axis != KTH_YZ)
        return KTH_VERIFY;
    uint8_t high;
    kth_status_t status = kth_read_reg(ch, 7, &high);
    if (status != KTH_OK) return status;
    // N32 settings on both sensors: plane, FW=0x66, RAM_HYS=0.
#ifdef GD_CONSOLE
    uint8_t comp=0;
    if(ch!=KTH_C && kth_read_reg(ch,0x12,&comp)!=KTH_OK)return KTH_VERIFY;
    const unsigned count = ch==KTH_C?4:7;
    const uint8_t addr[]={0x19,0x0d,6,7,0x11,0x12,0x16};
    // C is the low-speed output-side sensor. Use its deeper filter (FW=0xAA,
    // ~48 Hz position bandwidth, 14-bit effective resolution) to cut angle noise.
    const uint8_t value[]={axis,ch==KTH_C?0xAA:0x88,0,high&128,
                           ch==KTH_A?0x0c:0x14,(comp&0xf8)|2,8};
#else
    const unsigned count = 4u;
    const uint8_t addr[] = {0x19, 0x0d, 6, 7};
    const uint8_t value[] = {axis, 0x66, 0, high & 0x80u};
#endif
    uint32_t rx;
    if (!kth_transfer(ch, 0x20240101u, &rx)) status = KTH_TIMEOUT;
    for (unsigned i = 0; i < count && status == KTH_OK; ++i) {
        uint32_t cmd = 0x33000000u | ((uint32_t)addr[i] << 16) | ((uint32_t)value[i] << 8);
        if (!kth_transfer(ch, cmd, &rx)) status = KTH_TIMEOUT;
    }
    if (!kth_transfer(ch, 0x20241231u, &rx)) return KTH_TIMEOUT;
    for (unsigned i = 0; i < count && status == KTH_OK; ++i) {
        uint8_t actual;
        status = kth_read_reg(ch, addr[i], &actual);
        if (status == KTH_OK && actual != value[i]) status = KTH_VERIFY;
    }
    return status;
}

kth_status_t kth_setup_axis(unsigned i, uint8_t plane, uint8_t *actual)
{
    *actual = 0xff;
    kth_status_t config = plane ? kth_configure(i, plane) : KTH_OK;
    kth_status_t read = kth_read_reg(i, 0x19, actual);
    if (read != KTH_OK) return read;
    if (config != KTH_OK) return config;
    return plane && *actual != plane ? KTH_VERIFY : KTH_OK;
}

void kth_decode(kth_sample_t *s, const volatile uint16_t words[][2], const uint32_t *start, unsigned received)
{
    const unsigned previous=s->valid;
    s->valid = 0;
    for (unsigned i = 0; i < KTH_COUNT; ++i) {
        kth_channel_t *ch = &s->channel[i];
        if (!GD_KTH_ENABLE_A && i==KTH_A) {
            ch->status=KTH_DISABLED;
            continue;
        }
        uint32_t frame = ((uint32_t)words[i][0] << 16) | words[i][1];
        if (!(received&(1u<<i))) {
            ++ch->timeout;
            ch->status=KTH_TIMEOUT;
            continue;
        }
        ch->start_cycles = start[i];
        ch->status = kth_angle(frame, &ch->raw);
        if (ch->status == KTH_OK) {
            ch->good++;
            ch->last_good_cycles = start[i];
            s->valid |= 1u << i;
        } else if (ch->status == KTH_HEADER) ch->header_errors++;
        else ch->crc_errors++;
    }
    s->usable = s->valid | previous;
    s->sequence++;
}
