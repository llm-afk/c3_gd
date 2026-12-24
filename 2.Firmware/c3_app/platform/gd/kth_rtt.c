// Passive GD32 KTH7115 capture only. Build with KTH_RTT_20K=1.
#include "gd32c10x.h"
#include "kth.h"
#include "SEGGER_RTT.h"

typedef struct { uint32_t us; uint16_t b,c; } pair_t;
_Static_assert(sizeof(pair_t)==8 && SEGGER_RTT_MAX_NUM_UP_BUFFERS>=2,"JScope_t4u2u2");
static uint32_t ring[4096];
volatile struct {
    uint32_t state, b_cfg, c_cfg, polls, sent, full, missed, bus_error;
    uint32_t header_b, crc_b, header_c, crc_c, max_cycles;
} encoder_stats;

static bool setup(unsigned ch, volatile uint32_t *cfg) {
    uint8_t plane,fw,lo,hi;
    if(kth_setup_axis(ch,KTH_4Z,&plane)!=KTH_OK ||
       kth_read_reg(ch,0x0d,&fw)!=KTH_OK || kth_read_reg(ch,6,&lo)!=KTH_OK ||
       kth_read_reg(ch,7,&hi)!=KTH_OK) return false;
    *cfg=plane | (fw<<8) | (lo<<16) | ((hi&127u)<<24);
    return *cfg==0x6608;
}

int main(void) {
    const unsigned pa=GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10;
    const unsigned pb=GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15;
    rcu_periph_clock_enable(RCU_AF);
    rcu_periph_clock_enable(RCU_GPIOA);
    rcu_periph_clock_enable(RCU_GPIOB);
    GPIO_BC(GPIOA)=pa;
    GPIO_BC(GPIOB)=pb;
    gpio_init(GPIOA,GPIO_MODE_OUT_PP,GPIO_OSPEED_2MHZ,pa);
    gpio_init(GPIOB,GPIO_MODE_OUT_PP,GPIO_OSPEED_2MHZ,pb);
    rcu_periph_clock_enable(RCU_TIMER0);
    rcu_periph_reset_enable(RCU_TIMER0RST);
    rcu_periph_reset_disable(RCU_TIMER0RST);
    encoder_stats.state=1;
    if(SystemCoreClock!=120000000u) return 1;
    CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk;
    uint32_t start=kth_cycles();
    kth_bus_init();
    while(kth_cycles()-start<3000000u) {}
    encoder_stats.state=2;
    if(!setup(KTH_B,&encoder_stats.b_cfg) || !setup(KTH_C,&encoder_stats.c_cfg)) return 2;
    SEGGER_RTT_Init();
    if(SEGGER_RTT_ConfigUpBuffer(1,"JScope_t4u2u2",ring,sizeof ring,SEGGER_RTT_MODE_NO_BLOCK_SKIP)) return 3;
    encoder_stats.state=3;
    uint32_t next=kth_cycles()+6000u,us=0;
    for(;;) {
        while((int32_t)(kth_cycles()-next)<0) {}
        uint32_t t=kth_cycles();
        pair_t p={.us=us};
        uint32_t b,c;
        ++encoder_stats.polls;
        if(!kth_read_bc_parallel(&b,&c)) ++encoder_stats.bus_error;
        else {
            kth_status_t sb=kth_angle(b,&p.b),sc=kth_angle(c,&p.c);
            encoder_stats.header_b+=sb==KTH_HEADER;
            encoder_stats.crc_b+=sb==KTH_CRC;
            encoder_stats.header_c+=sc==KTH_HEADER;
            encoder_stats.crc_c+=sc==KTH_CRC;
            if(sb==KTH_OK && sc==KTH_OK) {
                if(SEGGER_RTT_WriteSkipNoLock(1,&p,sizeof p)) ++encoder_stats.sent;
                else ++encoder_stats.full;
            }
        }
        unsigned used=kth_cycles()-t;
        if(used>encoder_stats.max_cycles) encoder_stats.max_cycles=used;
        next+=6000u; us+=50u;
        if((int32_t)(kth_cycles()-next)>=0) {
            uint32_t skip=(kth_cycles()-next)/6000u+1u;
            next+=skip*6000u; us+=skip*50u;
            encoder_stats.missed+=skip;
        }
    }
}
