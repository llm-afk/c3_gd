#include <stdatomic.h>
#include "com_can.h"
#ifdef GD_CONSOLE
#include "gd_console_ident.h"
#include "gd_board.h"
#endif
#include "axis_trace.h"
#include "axis_resistance.h"
#include "sys_control.h"
#include "sys_params.h"
#include "od.h"
#include "host_pdo.h"
#include "update_pdo.h"
#include "task.h"
#include <string.h>

static uint16_t boot_node;

uint16_t com_can_node(void)
{
    return boot_node;
}

#ifdef C3_GD
#include "gd_rx.h"
static gd_rx_t rx;
bool com_can_push_from_isr(const com_can_frame_t *frame, BaseType_t *wake)
{
    return gd_rx_push(&rx,frame,wake);
}
#else
QueueHandle_t com_can_rx_queue;
static StaticQueue_t rx_queue_control;
static uint8_t rx_queue_storage[RX_QUEUE_DEPTH * sizeof(com_can_frame_t)];
#endif

static void send_reply(com_can_frame_t *frame)
{
    (void)com_can_ops.send_fifo(frame);
}

static atomic_bool rx_lost;

void com_can_rx_lost_from_isr(BaseType_t *woken)
{
    // 队列空时也要唤醒任务。队列满时已有唤醒源，连续丢失合并处理。
    static const com_can_frame_t wake;
    if (atomic_exchange(&rx_lost, true)) return;
#ifdef C3_GD
    (void)com_can_push_from_isr(&wake,woken);
#else
    (void)xQueueSendFromISR(com_can_rx_queue, &wake, woken);
#endif
}

static bool lost_frames(void)
{
    if (!atomic_load(&rx_lost)) return false;
    sys_request(SYS_DISABLE);
    // 与 FDCAN 中断互斥，防止清队列时把下一次丢帧通知一起清掉。
    taskENTER_CRITICAL();
#ifdef C3_GD
    gd_rx_flush(&rx);
#else
    xQueueReset(com_can_rx_queue);
#endif
    atomic_store(&rx_lost, false);
    taskEXIT_CRITICAL();
    return true;
}

// Keep servicing PDO and disable requests while the storage task verifies Flash.
static com_can_frame_t pending_config;
static bool waiting_config;

static void complete_config(void)
{
    if (!waiting_config) return;
    taskENTER_CRITICAL();
    const unsigned result = sys_fb.op[OP_SAVE];
    taskEXIT_CRITICAL();
    if (result == OP_RUNNING) return;
    if (result != OP_SUCCESS) pending_config.data[0] = CS_ERR;
    const uint16_t index = pending_config.data[1] | (uint16_t)pending_config.data[2] << 8;
    if (!com_can_ops.send_fifo(&pending_config)) return; // FIFO full, retry the ACK only
    waiting_config = false;
    if (result == OP_SUCCESS && index == OD_NODE_ID && node_id != boot_node)
        sys_node_restart_arm();
}

static void handle_sdo(com_can_frame_t *frame, uint16_t node)
{
    if (frame->dlc != 8u) return;

    const uint16_t index = frame->data[1] | (uint16_t)frame->data[2] << 8;
    frame->can_id = MSG_ID_SDO_SRV + node;
    if (waiting_config && index != OD_CONTROL && frame->data[0] != CS_R) {
        frame->data[0] = CS_ERR;
        memset(frame->data + 4, 0, 4);
    } else {
        if (od_exchange(frame->data)) {
            pending_config = *frame;
            waiting_config = true;
            complete_config();
            return;
        }
    }
    send_reply(frame);
}

// One outstanding Flash job. Preserve its header across unrelated CAN traffic.
static com_can_frame_t pending_iap;
static bool waiting_iap;

// 4-byte query: version, task (1 calibration / 2 identification), first point LE.
// 64-byte response: 16-byte header, four float results, 32 bytes of points.
static bool trace_page(uint8_t *d)
{
    unsigned kind = d[1], start = d[2] | (d[3] << 8);
    const bool live = d[0] == 2;
    if ((!live && d[0] != 1) || (kind != 1 && kind != 2)) return false;
    const bool cal = kind == 1;
    axis_trace_t *t = cal ? &cal_trace : &ident_trace;
    unsigned epoch = atomic_load(&t->epoch);
    if (epoch & 1) return false;
    unsigned meta = atomic_load_explicit(&t->meta, memory_order_acquire);
    unsigned count = meta & 65535u, stage = (meta >> 16) & 255u;
    if (cal && !(stage & 0x30)) count = 0; // wait for direction
    if (count > (cal ? CAL_SAMPLES : IDENT_SAMPLES) || start > count) return false;
#ifdef GD_CONSOLE
    if (cal && sys_fb.op[OP_CALIB]==OP_RUNNING) gd_cal_ping();
    if (!cal && sys_fb.op[OP_IDENT]==OP_RUNNING) gd_ident_ping();
#endif
    unsigned size = count - start;
    const unsigned offset = live ? 40u : 32u;
    const unsigned capacity = (64u-offset)/(cal ? 2u : 4u);
    if (size > capacity) size = capacity;
    memset(d+4, 0, 60);
    d[4] = sys_fb.op[cal ? OP_CALIB : OP_IDENT];
    d[5] = stage & 15;
    d[6] = meta >> 24;
#ifdef GD_CONSOLE
    if(cal && d[4]==OP_FAILED && !d[6]){
        unsigned faults=sys_error_bits(sys_errors());
        if(faults&AXIS_FAULT_BIT(AXIS_FAULT_OVERVOLTAGE))d[6]=8;
        else if(faults&AXIS_FAULT_BIT(AXIS_FAULT_UNDERVOLTAGE))d[6]=9;
    }
    if(cal && (gd_stage==5 || gd_stage==7) && d[4]==OP_FAILED)d[6]=7;
#endif
    d[7] = size;
    memcpy(d+8, &epoch, 4);
    d[12] = count;
    d[13] = count >> 8;
    d[14] = stage >> 4;
    d[15] = cal ? 0 : IDENT_DECIMATION * 10000u / AXIS_FAST_HZ; // 0.1 ms units
    for (unsigned i=0; i<4; ++i) {
        float v = atomic_load_explicit(&t->result[i], memory_order_relaxed);
        memcpy(d+16+4*i, &v, 4);
    }
    if (live) {
        // Same control-frame sample for both axes, independent of the trace offset.
        taskENTER_CRITICAL();
        const axis_dq_t current = axis_resistance_fb.current_a;
        taskEXIT_CRITICAL();
        memcpy(d+32, &current.d, 4);
        memcpy(d+36, &current.q, 4);
    }
    for (unsigned i=0; i<size; ++i) {
        unsigned j = start+i;
        if (cal) {
            unsigned v = atomic_load_explicit(&cal_points[j], memory_order_relaxed);
            if (j < 512 && (stage & 0x20)) v >>= 16;
            memcpy(d+offset+2*i, &v, 2);
        } else {
            unsigned v = atomic_load_explicit(&ident_points[j], memory_order_relaxed);
            memcpy(d+offset+4*i, &v, 4);
        }
    }
    return epoch == atomic_load(&t->epoch);
}

static void parse_frame(com_can_frame_t *frame, uint16_t node)
{
    if (!can_rx_matches(frame->can_id, node)) return;
    switch (get_msg_id(frame->can_id))
    {
        case MSG_ID_SDO_CLI:
            handle_sdo(frame, node);
            break;
        case MSG_ID_IAP_REQ:
            frame->can_id = MSG_ID_IAP_RESP + node;
            if (update_pdo_receive(frame, waiting_iap)) {
                send_reply(frame);
            } else {
                pending_iap.can_id = frame->can_id;
                pending_iap.dlc = frame->dlc;
                memcpy(pending_iap.data, frame->data, 4);
                waiting_iap = true;
            }
            break;
        case MSG_ID_TRACE_REQ:
            if (frame->dlc != 4 || !trace_page(frame->data)) break;
            frame->can_id = MSG_ID_TRACE_RESP + node;
            frame->dlc = canfd_len_to_dlc(64);
            send_reply(frame);
            break;
        case MSG_ID_STATUS_REQ:
            if (frame->dlc != 0) break;
            od_pack_status(frame->data);
            frame->can_id = MSG_ID_STATUS_RESP + node;
            frame->dlc = canfd_len_to_dlc(OD_STATUS_BYTES);
            send_reply(frame);
            break;
        case MSG_ID_RPDO_5:
            if (host_pdo_exchange(frame, node)) send_reply(frame);
            break;
        default:
            break;
    }
}

void com_can_init(void)
{
    // Latch once after FlashDB load, before configuring the hardware filter.
    boot_node = sys_node_valid(node_id) ? node_id : 1;
#ifndef C3_GD
    com_can_rx_queue = xQueueCreateStatic(RX_QUEUE_DEPTH, sizeof(com_can_frame_t),
                                          rx_queue_storage, &rx_queue_control);
    configASSERT(com_can_rx_queue != NULL);
#endif
}

void com_can_task(void *argument)
{
    (void)argument;
    // 节点地址重新上电后生效。
    const uint16_t active_node = com_can_node();
#ifdef C3_GD
    rx.owner = xTaskGetCurrentTaskHandle();
#endif
    com_can_ops.enable_rx_irq(); // 开启canfd中断

    com_can_frame_t frame;
    while (1)
    {
        complete_config();
        if (waiting_iap && update_pdo_result(&pending_iap)) {
            waiting_iap = false;
            send_reply(&pending_iap);
        }
        const TickType_t wait = (waiting_iap || waiting_config) ? 1u : portMAX_DELAY;
#ifdef C3_GD
        if (gd_rx_pop(&rx,&frame,wait)) {
#else
        if (xQueueReceive(com_can_rx_queue, &frame, wait) == pdPASS) {
#endif
            if (lost_frames()) continue;
            parse_frame(&frame, active_node);
        }
    }
}
