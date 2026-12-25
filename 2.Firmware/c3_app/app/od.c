#include "od.h"
#ifdef GD_SWEEP
#include "gd_sweep.h"
#endif
#ifdef C3_GD
#include "gd_board.h"
#include "kth_window.h"
#endif
#include "sys_params.h"
#include "sys_control.h"
#include "com_can.h"
#include "task.h"
#include <string.h>

static const OD_entry_t *find_entry(uint16_t index)
{
    size_t lo = 0, hi = ODObjsCount;
    while (lo < hi) {
        const size_t mid = lo + (hi - lo) / 2;
        const OD_entry_t *entry = &ODList[mid];
        if (entry->index == index) return entry;
        if (entry->index < index) lo = mid + 1;
        else hi = mid;
    }
    return NULL;
}

uint8_t OD_read(uint16_t idx, uint8_t *data)
{
#ifdef C3_GD
#ifdef GD_SWEEP
    uint32_t word;
    if (gd_sweep_read(idx,&word)) { memcpy(data,&word,4); return CS_R_ACK_4; }
#endif
    // Read-only contiguous words. Each volatile load is one aligned snapshot.
    if (idx >= 0x2615 && idx <= 0x261e) {
        uint32_t value = kth_window_word(idx);
        memcpy(data, &value, 4);
        return CS_R_ACK_4;
    }
#ifdef GD_CONSOLE
    if(idx>=0x2630 && idx<=0x2639){
        extern volatile float gd_bus_raw,gd_trip_raw,gd_trip_filtered;
        extern volatile unsigned gd_trip_tick,gd_ab_stats[8];
        extern volatile uint32_t gd_dog_feeds,gd_reset_flags;
        if(idx<=0x2632){
            float v=idx==0x2630?gd_bus_raw:idx==0x2631?gd_trip_raw:gd_trip_filtered;
            memcpy(data,&v,4);
        }else{
            uint32_t word=idx==0x2633?gd_trip_tick:idx==0x2634?gd_dog_feeds:
                          idx==0x2635?gd_reset_flags:gd_ab_stats[idx-0x2636];
            memcpy(data,&word,4);
        }
        return CS_R_ACK_4;
    }
#endif
    if (idx==0x2614) { uint32_t word=gd_gate_failure; memcpy(data,&word,4); return CS_R_ACK_4; }
    if (idx >= 0x2600 && idx <= 0x2613) {
        _Static_assert(sizeof gd_diag / sizeof gd_diag[0] == 19, "GD diagnostic range");
        uint32_t word = idx == 0x2613 ? gd_stage : gd_diag[idx - 0x2600];
        memcpy(data, &word, 4);
        return CS_R_ACK_4;
    }
#endif
    const OD_entry_t *entry = find_entry(idx);
    memset(data, 0, 4);
    if (!entry || !(entry->attribute & ATTR_R)) return CS_ERR;

    static const uint8_t ack[] = {CS_ERR, CS_R_ACK_1, CS_R_ACK_2, CS_ERR, CS_R_ACK_4};
    if (entry->datasize > 4 || ack[entry->datasize] == CS_ERR) return CS_ERR;

    taskENTER_CRITICAL();
    bool ok = true;
    if (entry->obj) {
        const void *value = (entry->attribute & ATTR_PARAM) ? sys_field_value(entry->obj, entry->datasize) : entry->obj;
        // ADC 中断可抢占任务临界区。对齐标量按固定宽度一次取值，避免跨提交拼字节。
        if (entry->datasize == 4) memcpy(data, value, 4);
        else if (entry->datasize == 2) memcpy(data, value, 2);
        else memcpy(data, value, 1);
    } else ok = entry->update_func && entry->update_func(data);
    taskEXIT_CRITICAL();
    return ok ? ack[entry->datasize] : CS_ERR;
}

uint8_t od_write(uint16_t idx, uint8_t *data, uint8_t size)
{
    const OD_entry_t *entry = find_entry(idx);
    bool ok = false;
#ifdef GD_SWEEP
    if (idx>=0x2620 && idx<=0x2628 && size==4) {
        uint32_t word;
        memcpy(&word,data,4);
        ok=gd_sweep_write(idx,word);
        memset(data,0,4);
        return ok ? CS_W_ACK : CS_ERR;
    }
#endif
    if (entry && (entry->attribute & ATTR_W) && size == entry->datasize) {
        if (entry->attribute & ATTR_PARAM) ok = sys_write_config(entry->obj, data, entry->datasize);
        else if (entry->update_func) ok = entry->update_func(data);
        else if (entry->obj) {
            taskENTER_CRITICAL();
            memcpy(entry->obj, data, size);
            taskEXIT_CRITICAL();
            ok = true;
        }
    }
    memset(data, 0, 4);
    return ok ? CS_W_ACK : CS_ERR;
}

// Expedited SDO, subindex zero. ODList defines all accessible objects.
bool od_exchange(uint8_t d[8])
{
    const uint16_t idx = d[1] | ((uint16_t)d[2] << 8);
    uint8_t cs = CS_ERR;
    if (d[3] == 0) {
        const unsigned size = d[0] == CS_W_1 ? 1 : d[0] == CS_W_2 ? 2 : d[0] == CS_W_4 ? 4 : 0;
        if (d[0] == CS_R) cs = OD_read(idx, d + 4);
        else if (size) cs = od_write(idx, d + 4, size);
    }
    if (cs == CS_ERR) memset(d + 4, 0, 4);
    d[0] = cs;
    if (cs != CS_W_ACK) return false;
    const OD_entry_t *entry = find_entry(idx);
    return entry && (entry->attribute & ATTR_PARAM);

}
