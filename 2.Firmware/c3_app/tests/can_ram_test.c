// Standalone simulation only. No platform drivers, real PWM, FlashDB or CAN hardware.
static void finish(unsigned line) __attribute__((noreturn));
#define CHECK(expr) do { if (!(expr)) finish(__LINE__); } while (0)
#define PDO_SIM
#define CAN_TASK_TEST
#include "pdo_test.c"

#ifdef __arm__
#define REPORT __attribute__((section(".report"),used))
#else
#define REPORT
#endif
REPORT volatile struct {
    uint32_t signature, complete, error_line, count;
    struct { uint32_t id, index, command, reply, value, state, pwm, faults; } trace[40];
} report;

static void finish(unsigned line)
{
    report.error_line=line;
    report.complete=line ? 0xBAD : 0x600D;
#ifdef __arm__
    for (;;) __asm volatile ("nop");
#else
    printf("SIM ONLY: %u CAN replies, error_line=%u\n",report.count,line);
    exit(line!=0);
#endif
}
static bool unsupported(void) { return false; }
static uint32_t zero_word(void) { return 0; }
const update_port_t update_port={.supported=unsupported,.image_length=zero_word,.image_crc=zero_word};
static com_can_frame_t response;
static bool have_reply;
static void enable_irq(void) {}
static bool send_fifo(com_can_frame_t *f)
{
    CHECK(!have_reply);
    response=*f;
    have_reply=true;
    return true;
}
const com_can_ops_t com_can_ops={enable_irq,send_fifo};
QueueHandle_t xQueueCreateStatic(unsigned n,unsigned size,void *store,StaticQueue_t *q)
{
    CHECK(n==RX_QUEUE_DEPTH && size==sizeof(com_can_frame_t) && store);
    return q;
}
BaseType_t xQueueSendFromISR(QueueHandle_t q, const void *data, BaseType_t *woken)
{
    (void)q; (void)data; (void)woken;
    finish(__LINE__);
}
int xQueueReset(QueueHandle_t q) { (void)q; finish(__LINE__); }

typedef struct { uint16_t index; uint8_t cs, ack; uint32_t value, ms; int pwm; } test_frame_t;
#define RD(i,ack) {i,CS_R,ack,0,5,0}
#define CMD(op,ack,ms,on) {0x2002,CS_W_2,ack,op,ms,on}
static const test_frame_t frames[]={
    RD(0x2505,CS_R_ACK_4), CMD(0x01,CS_ERR,5,0), CMD(0x03,CS_ERR,5,0),
    CMD(0xf2,CS_ERR,5,0), CMD(0xff,CS_ERR,5,0),
    RD(0x2226,CS_R_ACK_1), {0x2226,CS_W_1,CS_ERR,2,5,0},
    RD(0x2221,CS_ERR), RD(0x2231,CS_ERR),
    {0x2300,CS_W_4,CS_W_ACK,0x3d54fdf4,5,0}, RD(0x2300,CS_R_ACK_4),
    CMD(0xf1,CS_W_ACK,20,1), CMD(0x02,CS_W_ACK,10,0),
    CMD(0x01,CS_ERR,5,0), CMD(0xf1,CS_W_ACK,16000,0), RD(0x2102,CS_R_ACK_1),
    CMD(0x03,CS_W_ACK,20,0), RD(0x2101,CS_R_ACK_1),
    CMD(0xf2,CS_W_ACK,23000,0), RD(0x2103,CS_R_ACK_1),
    RD(0x2118,CS_R_ACK_4), RD(0x2119,CS_R_ACK_4), RD(0x211a,CS_R_ACK_4), RD(0x211b,CS_R_ACK_4),
    {0,0,0,0,5,0}, CMD(0x01,CS_W_ACK,10,1), {0,0,0,0,5,1},
    CMD(0x02,CS_W_ACK,10,0), CMD(0x01,CS_W_ACK,5,1),
    {0,0,0,0,10,0}, RD(0x2505,CS_R_ACK_4), CMD(0x01,CS_ERR,5,0),
    CMD(0xff,CS_W_ACK,230,0), RD(0x2505,CS_R_ACK_4)
};
int xQueueReceive(QueueHandle_t q,void *out,unsigned timeout)
{
    static unsigned step;
    CHECK(q==com_can_rx_queue && timeout==portMAX_DELAY);
    if (step) {
        const unsigned i=step-1;
        const test_frame_t *p=&frames[i];
        CHECK(have_reply && response.can_id==(p->index ? 0x581 : 0x191));
        CHECK(p->index ? response.dlc==8 && response.data[0]==p->ack : response.dlc==11);
        if (i==29) bad_encoder=true;
        sim_step(p->ms);
        uint32_t value;
        memcpy(&value,response.data+4,4);
        report.trace[i].id=response.can_id;
        report.trace[i].index=p->index;
        report.trace[i].command=p->value;
        report.trace[i].reply=response.data[0];
        report.trace[i].value=value;
        report.trace[i].state=axis_fb.state;
        report.trace[i].pwm=enabled;
        report.trace[i].faults=sys_error_bits(sys_errors());
        report.count=step;
#ifndef __arm__
        printf("%02u %03x %04x %08x %02x %08x state=%u pwm=%u errors=%08x\n",i,response.can_id,p->index,p->value,response.data[0],value,axis_fb.state,enabled,(unsigned)report.trace[i].faults);
#endif
        CHECK(enabled==p->pwm);
        if (!p->index) {
            float feedback[3];
            memcpy(feedback,response.data,sizeof feedback);
            CHECK(isfinite(feedback[0]) && isfinite(feedback[1]) && isfinite(feedback[2]));
        }
        if (i>=20 && i<=23) {
            const float model[]={.052f,.000042f,.000053f,.0056f};
            float estimate;
            memcpy(&estimate,&value,sizeof estimate);
            CHECK(fabsf(estimate-model[i-20])<.1f*model[i-20]);
        }
        if (i==0) CHECK(value==AXIS_FAULT_BIT(AXIS_FAULT_UNCALIBRATED));
        if (i==5) CHECK(value==1);
        if (i==10) CHECK(value==frames[9].value);
        if (i==15 || i==17 || i==19) CHECK(value==OP_SUCCESS);
        if (i==30) CHECK(value==AXIS_FAULT_BIT(AXIS_FAULT_ENCODER));
        if (i==31) { bad_encoder=false; sim_step(10); }
        if (i==33) CHECK(!value && axis_idle(&axis_fb));
        have_reply=false;
    }
    if (step==sizeof frames/sizeof frames[0]) finish(0);
    const test_frame_t *p=&frames[step++];
    com_can_frame_t f={.can_id=p->index ? 0x601 : 0x101,.dlc=p->index ? 8 : 10};
    f.data[0]=p->cs;
    memcpy(f.data+1,&p->index,2);
    memcpy(f.data+4,&p->value,4);
    memcpy(out,&f,sizeof f);
    return pdPASS;
}

int main(void)
{
    memset((void *)&report,0,sizeof report);
    report.signature=0x43335349;
    simulate=true;
    axis_encoder_cfg.pri_zero=(uint16_t)-1000;
    axis_encoder_cfg.sec_zero=65000;
    sim_step(230);
    com_can_init();
    com_can_task(NULL);
    finish(__LINE__);
}

#ifdef __arm__
extern unsigned __bss_start__,__bss_end__;
void ram_start(void)
{
    __asm volatile ("cpsid i");
    *(volatile unsigned *)0xe000ed88 |= 0xfu<<20;
    __asm volatile ("dsb\nisb" ::: "memory");
    memset(&__bss_start__,0,(uintptr_t)&__bss_end__-(uintptr_t)&__bss_start__);
    main();
}
#endif
