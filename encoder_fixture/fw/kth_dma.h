// TIMER3 CH1/CH2 -> DMA0 CH3/4 -> GPIOA/B atomic set/reset.
// Same 120 MHz clock as TIMER0. Event mode starts both counters at first TRGO.
// Anchor slots to the next ADC trigger. A and C precede B. No software CS edges during scans.
#ifndef GD_AB_GAP_SLOTS
#define GD_AB_GAP_SLOTS 2
#endif
enum { SLOT=500, SLOTS=2*GD_TOP/SLOT, EDGE=40, B_SLOT=SLOTS-7, WIDTH=4, A_SLOT=B_SLOT-WIDTH-GD_AB_GAP_SLOTS,
       A_ON=A_SLOT*SLOT+EDGE, B_ON=B_SLOT*SLOT+EDGE,
       SETUP=160, FINISH=B_ON+WIDTH*SLOT+160, AUX_AT=2*GD_TOP-3800 };
_Static_assert(2*GD_TOP==SLOTS*SLOT, "retime DMA schedule if PWM changes");
_Static_assert(GD_AB_GAP_SLOTS>=1 && GD_AB_GAP_SLOTS<=3, "A to B release time");
_Static_assert(AUX_AT+3*68*6<FINISH && FINISH<SLOTS*SLOT,"ADC and decode budget");
static const uint32_t cs_ab[SLOTS] = {
#if GD_KTH_ENABLE_A
    [A_SLOT]=(uint32_t)GPIO_PIN_4<<16, [A_SLOT+WIDTH]=GPIO_PIN_4,
#endif
    [B_SLOT]=(uint32_t)GPIO_PIN_15<<16, [B_SLOT+WIDTH]=GPIO_PIN_15
};
static const uint32_t cs_c[SLOTS] = {
    [A_SLOT]=(uint32_t)GPIO_PIN_6<<16, [A_SLOT+WIDTH]=GPIO_PIN_6
};
static volatile uint16_t words[KTH_COUNT][2];
#include "dual.h"
static uint16_t zero_word;
static uint32_t stamp[KTH_COUNT];
static unsigned launched, received;
static volatile bool stopped;
static volatile unsigned scan_ready;
static kth_sample_t prepared;
volatile uint32_t kth_missed[3], kth_cs_errors, kth_start_max[3], kth_late[3];

static void cs_stream(unsigned n, uint32_t port, const uint32_t *seq)
{
    DMA_CHCTL(DMA0,n)=0;
    DMA_CHPADDR(DMA0,n)=(uintptr_t)&GPIO_BOP(port);
    DMA_CHMADDR(DMA0,n)=(uintptr_t)seq;
    DMA_CHCNT(DMA0,n)=SLOTS;
    DMA_CHCTL(DMA0,n)=DMA_CHXCTL_DIR|DMA_CHXCTL_CMEN|DMA_CHXCTL_MNAGA|
        DMA_PERIPHERAL_WIDTH_32BIT|DMA_MEMORY_WIDTH_32BIT|DMA_PRIORITY_HIGH|DMA_CHXCTL_CHEN;
}

static void stop_lane(unsigned spi, unsigned dma, unsigned rx)
{
    SPI_CTL1(spi) &= ~(SPI_CTL1_DMAREN|SPI_CTL1_DMATEN);
    DMA_CHCTL(dma,rx)=0;
    DMA_CHCTL(dma,rx+1)=0;
    DMA_INTC(dma)=0xffu<<(4*rx);
}

void kth_dma_abort(void)
{
    stopped=true;
    TIMER_DMAINTEN(TIMER2)=0;
    TIMER_DMAINTEN(TIMER3)=0;
    TIMER_SMCFG(TIMER3)=0;
    TIMER_CTL0(TIMER3)=0;
    DMA_CHCTL(DMA0,3)=DMA_CHCTL(DMA0,4)=0;
    stop_lane(SPI0,DMA0,1);
    stop_lane(SPI2,DMA1,0);
    GPIO_BOP(GPIOA)=GPIO_PIN_4|GPIO_PIN_15;
    GPIO_BOP(GPIOB)=GPIO_PIN_6;
}

static void init_lane(unsigned spi, unsigned dma, unsigned rx)
{
    stop_lane(spi,dma,rx);
    DMA_CHPADDR(dma,rx)=DMA_CHPADDR(dma,rx+1)=(uintptr_t)&SPI_DATA(spi);
    DMA_CHMADDR(dma,rx+1)=(uintptr_t)&zero_word;
}

void kth_dma_init(void)
{
    rcu_periph_clock_enable(RCU_DMA0);
    rcu_periph_clock_enable(RCU_DMA1);
    rcu_periph_clock_enable(RCU_TIMER3);
    init_xy();
    bus_setup(SPI0,true);
    bus_setup(SPI2,true);
    init_lane(SPI0,DMA0,1);
    init_lane(SPI2,DMA1,0);
    timer_deinit(TIMER3);
    TIMER_CAR(TIMER3)=SLOT-1;
    TIMER_CH1CV(TIMER3)=TIMER_CH2CV(TIMER3)=EDGE;
    TIMER_SWEVG(TIMER3)=TIMER_SWEVG_UPG;
    TIMER_INTF(TIMER3)=0;
    DMA_INTC(DMA0)=0xff000u;
    cs_stream(3,GPIOA,cs_ab);
    cs_stream(4,GPIOB,cs_c);
    TIMER_DMAINTEN(TIMER3)=TIMER_DMAINTEN_CH1DEN|TIMER_DMAINTEN_CH2DEN;
    TIMER_SMCFG(TIMER3)=TIMER_SMCFG_TRGSEL_ITI0|TIMER_SLAVE_MODE_EVENT;
    TIMER_CH0CV(TIMER2)=AUX_AT;
    TIMER_CH1CV(TIMER2)=A_ON+SETUP;
    TIMER_CH2CV(TIMER2)=B_ON+SETUP;
    TIMER_CH3CV(TIMER2)=FINISH;
    TIMER_INTF(TIMER2)=0;
    TIMER_DMAINTEN(TIMER2)=TIMER_DMAINTEN_CH1IE|TIMER_DMAINTEN_CH2IE|TIMER_DMAINTEN_CH3IE;
    NVIC_SetPriority(TIMER2_IRQn,1);
    NVIC_ClearPendingIRQ(TIMER2_IRQn);
    NVIC_EnableIRQ(TIMER2_IRQn);
}

static void launch(unsigned i, unsigned spi, unsigned dma, unsigned rx, unsigned edge)
{
    const unsigned tx=rx+1;
    // collect() normally leaves both channels disabled. Recover a missed
    // collection without reprogramming a live descriptor.
    if ((DMA_CHCTL(dma,rx)|DMA_CHCTL(dma,tx))&DMA_CHXCTL_CHEN)
        stop_lane(spi,dma,rx);
    if (SPI_STAT(spi)&(SPI_STAT_TRANS|SPI_STAT_CONFERR)) return;
    // Drain a leftover word after an interrupted transfer (DATA then STAT).
    if (SPI_STAT(spi)&(SPI_STAT_RBNE|SPI_STAT_RXORERR)) {
        (void)SPI_DATA(spi); (void)SPI_STAT(spi);
    }
    unsigned ctl=DMA_PERIPHERAL_WIDTH_16BIT|DMA_MEMORY_WIDTH_16BIT|DMA_PRIORITY_HIGH;
    DMA_CHMADDR(dma,rx)=(uintptr_t)words[i];
    DMA_CHCNT(dma,rx)=DMA_CHCNT(dma,tx)=2;
    DMA_CHCTL(dma,rx)=ctl|DMA_CHXCTL_MNAGA|DMA_CHXCTL_CHEN;
    if(i<2){
        DMA_CHMADDR(dma,tx)=(uintptr_t)cmd_xy[i];
        ctl|=DMA_CHXCTL_MNAGA;
    }
    DMA_CHCTL(dma,tx)=ctl|DMA_CHXCTL_DIR|DMA_CHXCTL_CHEN;
    const unsigned ab=GPIO_OCTL(GPIOA)&(GPIO_PIN_4|GPIO_PIN_15);
    const bool selected=i==KTH_C ? !(GPIO_OCTL(GPIOB)&GPIO_PIN_6) :
        ab==(i==KTH_A ? GPIO_PIN_15 : GPIO_PIN_4);
    // 512 ticks of SCK plus 1 us hold and bus/arbitration margin.
    unsigned elapsed=TIMER_CNT(TIMER2)-edge;
    if (elapsed>=SETUP && elapsed<WIDTH*SLOT && elapsed-SETUP>kth_start_max[i])
        kth_start_max[i]=elapsed-SETUP;
    if (elapsed<SETUP || elapsed>WIDTH*SLOT-1300u) ++kth_late[i];
    if (stopped || !selected || elapsed<SETUP || elapsed>WIDTH*SLOT-1300u) {
        stop_lane(spi,dma,rx);
        return;
    }
    stamp[i]=kth_cycles();
    SPI_CTL1(spi)|=SPI_CTL1_DMAREN|SPI_CTL1_DMATEN;
    launched|=1u<<i;
    if (stopped) stop_lane(spi,dma,rx);
}

static void collect(unsigned i,unsigned spi,unsigned dma,unsigned rx)
{
    unsigned flags=(DMA_INTF(dma)>>(4*rx))&255;
    if ((launched&(1u<<i)) && (flags&0xaau)==0x22u &&
        !DMA_CHCNT(dma,rx) && !DMA_CHCNT(dma,rx+1) &&
        !(SPI_STAT(spi)&(SPI_STAT_TRANS|SPI_STAT_RBNE|SPI_STAT_RXORERR|SPI_STAT_CONFERR)))
        received|=1u<<i;
    stop_lane(spi,dma,rx);
}

void TIMER2_IRQHandler(void)
{
    const unsigned events=TIMER_INTF(TIMER2)&(TIMER_INTF_CH1IF|TIMER_INTF_CH2IF|TIMER_INTF_CH3IF);
    TIMER_INTF(TIMER2)=~events;
    if (stopped) return;
    if (events&TIMER_INTF_CH1IF) {
        launched=received=0;
        if (GD_KTH_ENABLE_A) launch(KTH_A,SPI0,DMA0,1,A_ON);
        launch(KTH_C,SPI2,DMA1,0,A_ON);
    }
    if (events&TIMER_INTF_CH2IF) {
        if (GD_KTH_ENABLE_A) collect(KTH_A,SPI0,DMA0,1);
        launch(KTH_B,SPI0,DMA0,1,B_ON);
    }
    if (events&TIMER_INTF_CH3IF) {
        collect(KTH_B,SPI0,DMA0,1);
        collect(KTH_C,SPI2,DMA1,0);
        if (TIMER_CNT(TIMER2)<FINISH || (DMA_INTF(DMA0)&0x88000u)) received=0;
        unsigned special=0;
        for(unsigned i=0;i<2;i++)if(cmd_xy[i][0]){
            special|=1u<<i;
            ack_xy(i,(received>>i)&1u,((uint32_t)words[i][0]<<16)|words[i][1]);
        }
        kth_decode(&prepared,words,stamp,received&~special);
        for(unsigned i=0;i<2;i++){
            if(special&(1u<<i)){
                prepared.channel[i].timeout--;
                prepared.channel[i].status=KTH_DISABLED;
            }
            next_xy(i);
        }
        launched=received=0;
        __DMB();
        scan_ready=1;
    }
}

// The ADC consumer never waits. A single failed channel can hold its last
// good sample for one period. The raw diagnostics always report freshness.
void kth_dma_take(kth_sample_t *out)
{
    const unsigned flags=DMA_INTF(DMA0)>>12;
    DMA_INTC(DMA0)=0xff000u;
    if ((flags&0xaau)!=0x22u) { ++kth_cs_errors; scan_ready=0; }
    if (!scan_ready) {
        prepared=*out;
        kth_decode(&prepared,words,stamp,0);
    }
    scan_ready=0;
    for (unsigned i=0;i<3;i++) {
        if (prepared.channel[i].status==KTH_TIMEOUT) ++kth_missed[i];
        prepared.channel[i].axis=out->channel[i].axis;
        prepared.channel[i].config_status=out->channel[i].config_status;
    }
    *out=prepared;
}
