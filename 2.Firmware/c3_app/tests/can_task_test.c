// Run the real CAN task on a deterministic input queue, without a CAN controller.
#define CAN_TASK_TEST
#define PDO_SIM
#include "pdo_test.c"

static unsigned wakes;
static bool full;
static com_can_frame_t wake_frame;

BaseType_t xQueueSendFromISR(QueueHandle_t queue, const void *frame, BaseType_t *woken)
{
    CHECK(queue == com_can_rx_queue && woken);
    ++wakes;
    if (full) return 0;
    memcpy(&wake_frame, frame, sizeof wake_frame);
    *woken = 1;
    return pdPASS;
}

static unsigned resets;
int xQueueReset(QueueHandle_t queue)
{
    CHECK(queue == com_can_rx_queue);
    ++resets;
    return pdPASS;
}

static bool irq_enabled, sent, refuse_tx;
static com_can_frame_t response;
static void enable_irq(void) { irq_enabled = true; }
static bool send_fifo(com_can_frame_t *frame)
{
    if (refuse_tx) { refuse_tx=false; return false; }
    CHECK(!sent);
    response = *frame;
    sent = true;
    return true;
}
const com_can_ops_t com_can_ops = {enable_irq,send_fifo};

QueueHandle_t xQueueCreateStatic(unsigned count, unsigned size, void *store, StaticQueue_t *queue)
{
    CHECK(count == RX_QUEUE_DEPTH && size == sizeof(com_can_frame_t) && store && queue);
    return queue;
}

static void expect_sdo(unsigned cs)
{
    CHECK(sent && response.can_id == 0x580 + node_id && response.dlc == 8 && response.data[0] == cs);
}
static void expect_pdo(unsigned length)
{
    CHECK(sent && response.can_id == 0x190 + node_id && canfd_dlc_to_len(response.dlc) == length);
}

static void check_status(void)
{
    CHECK(sent && response.can_id == 0x280 + com_can_node() && response.dlc == 13);
    const uint8_t *d = response.data;
    uint8_t value[4];
    CHECK(OD_read(0x2100, value) == CS_R_ACK_2 && !memcmp(value, d, 2));
    CHECK(d[2] == 1 && d[3] == sys_fb.calibrated);
    const uint16_t indices[] = {0x2110, 0x2111, 0x2117, 0x2504, 0x2505};
    const unsigned offsets[] = {4, 8, 16, 20, 24};
    for (unsigned i=0; i<5; ++i)
        CHECK(OD_read(indices[i], value) == CS_R_ACK_4 && !memcmp(value, d+offsets[i], 4));
    for (unsigned i=0; i<4; ++i)
        CHECK(OD_read(0x2101+i, value) == CS_R_ACK_1 && value[0] == d[12+i]);
    CHECK(!memcmp(d+28, &sys_fb.dirty_groups, 4));
}

int xQueueReceive(QueueHandle_t queue, void *output, unsigned timeout)
{
    static unsigned step;
    if (step==48 && timeout==1u) {
        CHECK(sys_update_queued() && !enabled);
        sim_step(1);
        return 0;
    }
    CHECK(irq_enabled && queue == com_can_rx_queue && timeout == portMAX_DELAY);
    // Interleave status requests with MIT, a latched fault and a pending NodeID change.
    static unsigned queried;
    static axis_mit_cmd_t before;
    if (step == 7 || step == 33 || step == 42) {
        if (queried != step) {
            if (step == 7) expect_pdo(20);
            else if (step == 33) expect_sdo(CS_ERR);
            else CHECK(!sent);
            queried = step;
            before = axis_cmd.mit;
            com_can_frame_t query = {.can_id=0x300+com_can_node()};
            memset(query.data, 0xa5, sizeof query.data);
            memcpy(output, &query, sizeof query);
            sent = false;
            return pdPASS;
        }
        check_status();
        CHECK(!memcmp(&before, &axis_cmd.mit, sizeof before));
    }
    sim_step(10);
    com_can_frame_t pdo = {.can_id=0x100+node_id, .dlc=10};
    com_can_frame_t sdo = {.can_id=0x600+node_id, .dlc=8, .data={CS_W_2,2,0x20,0,1}};
    com_can_frame_t update = {.can_id=0x600+node_id, .dlc=8, .data={CS_W_4,0x50,0x1f,UPDATE_BEGIN,100}};
    com_can_frame_t *next = &pdo;
    switch (step++) {
    case 0: pdo.can_id ^= 1; break;
    case 1: CHECK(!sent && !enabled); pdo.dlc=12; break;
    case 2: CHECK(!sent && !enabled); pdo.dlc=11; break;
    case 3: CHECK(!sent && !enabled); next=&sdo; sdo.data[4]=16; break;
    case 4: expect_sdo(CS_ERR); CHECK(!enabled); break;
    case 5: expect_pdo(20); CHECK(!enabled); next=&sdo; break;
    case 6: expect_sdo(CS_W_ACK); CHECK(enabled && axis_fb.state==AXIS_MIT);
            memcpy(pdo.data, &(float){1.25f}, 4); break;
    case 7: CHECK(enabled && axis_cmd.mit.position_rad==1.25f); next=&sdo; sdo.data[4]=8; break;
    case 8: expect_sdo(CS_ERR); CHECK(enabled && axis_fb.state==AXIS_MIT); break;
    case 9: expect_pdo(20); next=&sdo; sdo.data[4]=2; break;
    case 10: expect_sdo(CS_W_ACK); CHECK(!enabled && !axis_fb.pwm_enabled);
             next=&sdo; sdo.data[4]=0x03; break;
    case 11: expect_sdo(CS_W_ACK); CHECK(!enabled && sys_fb.op[OP_ZERO]==OP_SUCCESS);
             next=&sdo; sdo.data[4]=0xf1; break;
    case 12: expect_sdo(CS_W_ACK); CHECK(enabled && axis_fb.state==AXIS_ENCODER_CALIB);
             next=&sdo; sdo.data[4]=SYS_DISABLE; break;
    case 13: expect_sdo(CS_W_ACK); CHECK(!enabled && !sys_request(SYS_ENABLE));
             CHECK(sys_request(SYS_CALIBRATE)); sim_step(16000); CHECK(sys_fb.calibrated);
             next=&sdo; sdo.data[3]=1; break;
    case 14: expect_sdo(CS_ERR); CHECK(!enabled); next=&sdo;
             sdo.data[0]=CS_R; sdo.data[1]=0x40; break;
    case 15: expect_sdo(CS_R_ACK_1); CHECK(response.data[4]==node_id); next=&sdo; sdo.data[0]=CS_W_1; break;
    case 16: expect_sdo(CS_ERR); next=&sdo; sdo.data[0]=CS_W_4; break;
    case 17: expect_sdo(CS_ERR); next=&sdo; sdo.data[0]=CS_R; break;
    case 18: expect_sdo(CS_R_ACK_2); CHECK(!response.data[4] && !response.data[5]);
             next=&update; update.data[0]=CS_R; update.data[3]=0; break;
    case 19: expect_sdo(CS_ERR); next=&update; break;
    case 20: expect_sdo(CS_ERR); next=&update; update.dlc=15; break;
    case 21: CHECK(!sent && sys_update_state()==UPDATE_IDLE); next=&sdo; sdo.data[4]=0xff; break;
    case 22: expect_sdo(CS_ERR); CHECK(!enabled); pdo.can_id=0x700+node_id; break;
    case 23: CHECK(!sent && !enabled); next=&sdo; break;
    case 24: {
        expect_sdo(CS_W_ACK);
        CHECK(enabled);
        BaseType_t woken = 0;
        com_can_rx_lost_from_isr(&woken);
        com_can_rx_lost_from_isr(&woken);
        CHECK(woken && wakes == 1);
        next = &wake_frame; // 后续没有真实帧。
        break;
    }
    case 25: {
        CHECK(!sent && !enabled && resets == 1);
        full = true;
        BaseType_t woken = 0;
        com_can_rx_lost_from_isr(&woken);
        CHECK(!woken && wakes == 2);
        next = &sdo; // 满队列中的旧使能帧不能重新开桥。
        break;
    }
    case 26: CHECK(!sent && !enabled && resets==2); refuse_tx=true; break;
    case 27: CHECK(!sent && !enabled && !refuse_tx);
             next=&sdo; sdo.data[0]=CS_R; sdo.data[1]=0; sdo.data[2]=0x24; break;
    case 28: expect_sdo(CS_ERR); break;
    case 29: expect_pdo(20); next=&sdo; sdo.data[4]=0xf2; break;
    case 30: expect_sdo(CS_W_ACK); CHECK(enabled && axis_fb.state==AXIS_OFFLINE_IDENT);
             next=&sdo; sdo.data[2]=0x23; sdo.data[1]=0; sdo.data[0]=CS_W_4;
             memcpy(sdo.data+4,&(float){.06f},4); break;
    case 31: expect_sdo(CS_ERR); CHECK(enabled); bad_encoder=true; next=&sdo; break;
    case 32: expect_sdo(CS_ERR); CHECK(!enabled && axis_fb.fault_latched);
             next=&sdo; sdo.data[4]=0xf1; break;
    case 33: CHECK(!enabled && axis_fb.fault_latched); next=&sdo; sdo.data[4]=0xf2; break;
    case 34: expect_sdo(CS_ERR); next=&sdo; sdo.data[0]=CS_R;
             sdo.data[1]=5; sdo.data[2]=0x25; break;
    case 35: expect_sdo(CS_R_ACK_4); CHECK(response.data[4]==AXIS_FAULT_BIT(AXIS_FAULT_ENCODER));
             bad_encoder=false; sim_step(5); next=&sdo; sdo.data[4]=0xff; break;
    case 36: expect_sdo(CS_W_ACK); sim_step(230); CHECK(!enabled && axis_idle(&axis_fb));
             next=&sdo; sdo.data[2]=0x23; sdo.data[1]=0; sdo.data[0]=CS_W_4;
             memcpy(sdo.data+4,&(float){.06f},4); break;
    case 37: expect_sdo(CS_W_ACK); CHECK(!enabled && sys_params_status.saved==(1u<<PARAM_CURRENT));
             next=&sdo; sdo.data[2]=0x23; sdo.data[1]=0; sdo.data[0]=CS_R; break;
    case 38: expect_sdo(CS_R_ACK_4); CHECK(!memcmp(response.data+4,&(float){.06f},4));
             next=&sdo; sdo.data[1]=0x40; sdo.data[0]=CS_W_1;
             sdo.data[4]=node_id==127 ? 1 : node_id+1; break;
    case 39: CHECK(sent && response.can_id==0x580+com_can_node() && response.data[0]==CS_W_ACK);
             CHECK(node_id==(com_can_node()==127 ? 1 : com_can_node()+1));
             next=&sdo; sdo.data[1]=0x40; sdo.data[0]=CS_R; break;
    case 40: CHECK(!sent); // New address is not active until reboot.
             next=&sdo; sdo.can_id=0x600+com_can_node(); sdo.data[1]=0x40; sdo.data[0]=CS_R; break;
    case 41: CHECK(sent && response.can_id==0x580+com_can_node() && response.data[0]==CS_R_ACK_1);
             CHECK(response.data[4]==node_id);
             pdo.can_id=0x300+node_id; pdo.dlc=0; break;
    case 42: pdo.can_id=0x300+com_can_node(); pdo.dlc=1; break;
    case 43: CHECK(!sent); pdo.can_id=0x300+com_can_node(); pdo.dlc=10; break;
    case 44: CHECK(!sent); pdo.can_id=0x280+com_can_node(); pdo.dlc=13; break;
    case 45: CHECK(!sent && !enabled);
             pdo.can_id=0x680+node_id; pdo.dlc=8; break;
    case 46: CHECK(!sent); pdo.can_id=0x680+com_can_node(); pdo.dlc=8;
             memcpy(pdo.data,(uint8_t[]){CS_R,0x50,0x1F,0,0,0,0,0},8); break;
    case 47: CHECK(sent && response.can_id==0x500+com_can_node() && response.dlc==8);
             CHECK(response.data[0]==CS_R_ACK_4 && response.data[4]==UPDATE_IDLE);
             CHECK(!sys_request(SYS_ENABLE) && !sys_update_permitted());
             for (unsigned i=0;i<199;i++) CHECK(!sys_node_restart_due());
             CHECK(sys_node_restart_due() && !enabled);
             pdo.can_id=0x680+com_can_node(); pdo.dlc=8;
             memcpy(pdo.data,(uint8_t[]){CS_W_4,0x50,0x1F,1,128,0,0,0},8); break;
    case 48: CHECK(sent && response.data[0]==CS_W_ACK && sys_update_state()==UPDATE_RECEIVING);
             CHECK(!enabled && !sys_encoder_dirty() && !(sys_fb.dirty_groups & (1u<<PARAM_NODE_ID)));
             printf("PASS CAN task dispatch, SDO controls, PDO5, status PDO, IAP, node %u\n",(unsigned)com_can_node());
             exit(0);
    default: abort();
    }
    sent = false;
    memcpy(output, next, sizeof(*next));
    return pdPASS;
}

int main(int argc, char **argv)
{
    CHECK(argc==2);
    node_id=(uint16_t)atoi(argv[1]);
    sim_init();
    com_can_init();
    CHECK(com_can_rx_queue && !irq_enabled);
    const uint16_t active = com_can_node();
    CHECK(active == node_id);
    unsigned accepted=0;
    for (unsigned id=0; id<=0x7ff; ++id) {
        const bool expected = (id % 128u) == active;
        CHECK(((id & CAN_NODE_MASK) == active) == expected);
        CHECK(can_rx_matches(id, active) == expected);
        if (expected) {
            CHECK(get_msg_id(id)==(id/128u)*128u);
            ++accepted;
        }
    }
    CHECK(accepted==16 && !can_rx_matches(0x900u+active,active));
    com_can_task(NULL);
    return 1;
}
