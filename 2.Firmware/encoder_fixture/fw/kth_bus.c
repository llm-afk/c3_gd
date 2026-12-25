#include "gd32c10x.h"
#include "kth.h"

// U3 on the drive board. Schematic SPI1/SPI3 are GD SPI0/SPI2.
typedef struct { uint32_t spi, port, cs; } device_t;
static const device_t devices[] = {
    { SPI0, GPIOA, GPIO_PIN_4 }, { SPI0, GPIOA, GPIO_PIN_15 },
    { SPI2, GPIOB, GPIO_PIN_6 }
};

uint32_t kth_cycles(void) { return DWT->CYCCNT; }

static void interval(void)
{
    // At 120 MHz, at least 1 us. Never wait on a stopped cycle counter.
    __asm volatile (".rept 120\n nop\n .endr" ::: "memory");
}

static void register_gap(void)
{
    uint32_t start = kth_cycles();
    for (unsigned n=0; n<4096 && kth_cycles()-start<3600u; ++n) __NOP();
}

static void bus_setup(uint32_t spi, bool slow)
{
    spi_parameter_struct cfg;
    spi_i2s_deinit(spi);
    spi_struct_para_init(&cfg);
    cfg.trans_mode = SPI_TRANSMODE_FULLDUPLEX;
    cfg.device_mode = SPI_MASTER;
    cfg.frame_size = SPI_FRAMESIZE_16BIT;
    cfg.clock_polarity_phase = SPI_CK_PL_HIGH_PH_2EDGE;
    cfg.nss = SPI_NSS_SOFT;
    // Register writes require >100 ns high after bit 24. 3.75 MHz then 7.5 MHz.
    cfg.prescale = spi == SPI0 ? (slow ? SPI_PSC_32 : SPI_PSC_16)
                               : (slow ? SPI_PSC_16 : SPI_PSC_8);
    cfg.endian = SPI_ENDIAN_MSB;
    spi_init(spi, &cfg);
    spi_enable(spi);
}

void kth_bus_init(void)
{
    rcu_periph_clock_enable(RCU_SPI0);
    rcu_periph_clock_enable(RCU_SPI2);
    gpio_pin_remap_config(GPIO_SWJ_SWDPENABLE_REMAP, ENABLE);
    for (unsigned i = 0; i < KTH_COUNT; ++i) {
        gpio_bit_set(devices[i].port, devices[i].cs);
        gpio_init(devices[i].port, GPIO_MODE_OUT_PP, GPIO_OSPEED_50MHZ, devices[i].cs);
    }
    gpio_init(GPIOA, GPIO_MODE_AF_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_5 | GPIO_PIN_7);
    gpio_init(GPIOB, GPIO_MODE_AF_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_3 | GPIO_PIN_5);
    gpio_init(GPIOA, GPIO_MODE_IPD, GPIO_OSPEED_50MHZ, GPIO_PIN_6);
    gpio_init(GPIOB, GPIO_MODE_IPD, GPIO_OSPEED_50MHZ, GPIO_PIN_4);
    bus_setup(SPI0, false);
    bus_setup(SPI2, false);
}

static bool ready(uint32_t spi, uint32_t mask, uint32_t want, uint32_t start, uint32_t limit)
{
    for (unsigned n = 0; n < 256; ++n) {
        uint32_t flags = SPI_STAT(spi);
        if (flags & (SPI_STAT_CONFERR | SPI_STAT_RXORERR)) return false;
        if ((flags & mask) == want) return true;
        if (kth_cycles() - start >= limit) break;
    }
    return false;
}

bool kth_transfer(unsigned i, uint32_t tx, uint32_t *rx)
{
    if (i >= KTH_COUNT) return false;
    const device_t *dev = &devices[i];
    const uint32_t spi = dev->spi;
    const bool write = (tx >> 24) == 0x33;
    if (write) bus_setup(spi, true);
    uint32_t start = kth_cycles(), reply = 0;
    uint32_t limit = write ? 2400u : 1200u;
    bool ok = !(SPI_STAT(spi) & (SPI_STAT_RBNE | SPI_STAT_TRANS));
    GPIO_BC(dev->port) = dev->cs;
    interval();
    for (unsigned k = 0; ok && k < 2; ++k) {
        ok = ready(spi, SPI_STAT_TBE, SPI_STAT_TBE, start, limit);
        if (!ok) break;
        SPI_DATA(spi) = (uint16_t)(tx >> 16);
        tx <<= 16;
        ok = ready(spi, SPI_STAT_RBNE, SPI_STAT_RBNE, start, limit);
        if (ok) reply = (reply << 16) | (uint16_t)SPI_DATA(spi);
    }
    ok = ok && ready(spi, SPI_STAT_TRANS, 0, start, limit);
    interval();
    GPIO_BOP(dev->port) = dev->cs;
    register_gap();
    if (!ok || write) bus_setup(spi, false);
    if (ok) *rx = reply;
    return ok;
}

#ifdef GD_KTH_RTT
// Both 7.5 MHz SPI ports sample the same slot. Never stall on a missing reply.
bool kth_read_bc_parallel(uint32_t *b,uint32_t *c)
{
    const unsigned limit=2400u;
    uint32_t t=kth_cycles(),x=0,y=0;
    GPIO_BC(GPIOA)=GPIO_PIN_15;
    GPIO_BC(GPIOB)=GPIO_PIN_6;
    interval();
    bool ok=true;
    for(unsigned i=0;i<2;i++) {
        if(!ready(SPI0,SPI_STAT_TBE,SPI_STAT_TBE,t,limit) ||
           !ready(SPI2,SPI_STAT_TBE,SPI_STAT_TBE,t,limit)) { ok=false; break; }
        SPI_DATA(SPI0)=0;
        SPI_DATA(SPI2)=0;
        if(!ready(SPI0,SPI_STAT_RBNE,SPI_STAT_RBNE,t,limit) ||
           !ready(SPI2,SPI_STAT_RBNE,SPI_STAT_RBNE,t,limit)) { ok=false; break; }
        x=(x<<16)|(uint16_t)SPI_DATA(SPI0);
        y=(y<<16)|(uint16_t)SPI_DATA(SPI2);
    }
    ok=ok && ready(SPI0,SPI_STAT_TRANS,0,t,limit) && ready(SPI2,SPI_STAT_TRANS,0,t,limit);
    interval();
    GPIO_BOP(GPIOA)=GPIO_PIN_15;
    GPIO_BOP(GPIOB)=GPIO_PIN_6;
    if(!ok) { bus_setup(SPI0,false); bus_setup(SPI2,false); return false; }
    *b=x; *c=y;
    return true;
}
#else
#include "gd_plan.h"
#include "kth_dma.h"
#endif

#include "fixture_lane.h"
// KTH7115 section 7.6: exactly 24 clocks under one encoder select. No device ACK.
// The motor and DMA scan have been permanently parked before entering here.
static bool mtp_send24(unsigned i){
    static const uint8_t bytes[]={0x22,0x55,0xaa};
    bus_setup(SPI0,true);
    spi_disable(SPI0);
    SPI_CTL0(SPI0)&=~SPI_CTL0_FF16;
    spi_enable(SPI0);
    interval();
    if((SPI_STAT(SPI0)&(SPI_STAT_RBNE|SPI_STAT_TRANS)) ||
       (SPI_CTL0(SPI0)&SPI_CTL0_FF16))return false;
    uint32_t start=kth_cycles();
    bool ok=true;
    GPIO_BC(devices[i].port)=devices[i].cs;
    interval();
    for(unsigned n=0;n<3;n++){
        if(!ready(SPI0,SPI_STAT_TBE,SPI_STAT_TBE,start,6000u)){ok=false;break;}
        SPI_DATA(SPI0)=bytes[n];
        if(!ready(SPI0,SPI_STAT_RBNE,SPI_STAT_RBNE,start,6000u)){ok=false;break;}
        (void)SPI_DATA(SPI0);
    }
    ok=ok && ready(SPI0,SPI_STAT_TRANS,0,start,6000u);
    interval();
    GPIO_BOP(devices[i].port)=devices[i].cs;
    return ok;
}
static bool matches_reg(unsigned i,uint8_t addr,uint8_t value,uint8_t mask){
    uint8_t v;
    return kth_read_reg(i,addr,&v)==KTH_OK && (v&mask)==value;
}
static bool profile_ok(unsigned i){
    return matches_reg(i,0x19,6,255) && matches_reg(i,0x11,profile_value(i,1),255) &&
           matches_reg(i,0x12,profile_value(i,0),7) && matches_reg(i,0x0d,0x88,255) &&
           matches_reg(i,6,0,255) && matches_reg(i,7,0,127);
}
unsigned fixture_program(unsigned i){
    static unsigned used;
    if(i>1 || !FIX_ENABLED(i) || (used&(1u<<i)) || !stopped || gd_sweep_active() || (TIMER_CCHP(TIMER0)&TIMER_CCHP_POEN))return 4;
    used|=1u<<i;
    register_gap();
    bus_setup(SPI0,false);
    if(!profile_ok(i) || !matches_reg(i,0x16,0,255) || !matches_reg(i,0x72,0,0xf0))return 4;
    uint32_t rx;
    if(!kth_transfer(i,0x20240101u,&rx) ||
       !kth_transfer(i,0x33160800u,&rx) || !matches_reg(i,0x16,8,255) ||
       gd_sweep_active() || (TIMER_CCHP(TIMER0)&TIMER_CCHP_POEN)){
        kth_transfer(i,0x20241231u,&rx);
        return 4;
    }
    return mtp_send24(i)?1:5;
}
bool fixture_finish(unsigned i){
    uint32_t rx;
    bus_setup(SPI0,false);
    return kth_transfer(i,0x20241231u,&rx) && matches_reg(i,0x16,8,255) && profile_ok(i);
}
