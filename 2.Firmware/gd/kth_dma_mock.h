// Host model of the actual timer IRQ and DMA descriptors.
#include <string.h>
enum { DMA0,DMA1,SPI0=0,SPI2=1,GPIOA=0,GPIOB=1,TIMER2=0,TIMER3=1,
       RCU_DMA0,RCU_DMA1,RCU_TIMER3,TIMER2_IRQn,GD_TOP=6000,
       GPIO_PIN_4=16,GPIO_PIN_15=32768,GPIO_PIN_6=64 };
static unsigned spi_ctl[2],spi_stat[2],spi_data[2],mock_flags[2],clear[2],gpio[2],bop[2];
static uintptr_t pa[2][5],ma[2][5],count[2][5],mock_ctl[2][5];
static unsigned tim[2][11];
#define GPIO_BOP(p) bop[p]
#define GPIO_OCTL(p) gpio[p]
#define SPI_CTL1(p) spi_ctl[p]
#define SPI_STAT(p) spi_stat[p]
#define SPI_DATA(p) spi_data[p]
#define DMA_INTF(p) mock_flags[p]
#define DMA_INTC(p) clear[p]
#define DMA_CHCTL(p,c) mock_ctl[p][c]
#define DMA_CHCNT(p,c) count[p][c]
#define DMA_CHMADDR(p,c) ma[p][c]
#define DMA_CHPADDR(p,c) pa[p][c]
#define TIMER_CTL0(t) tim[t][0]
#define TIMER_CAR(t) tim[t][1]
#define TIMER_CH0CV(t) tim[t][2]
#define TIMER_CH1CV(t) tim[t][3]
#define TIMER_CH2CV(t) tim[t][4]
#define TIMER_CH3CV(t) tim[t][5]
#define TIMER_CNT(t) tim[t][6]
#define TIMER_SMCFG(t) tim[t][7]
#define TIMER_SWEVG(t) tim[t][8]
#define TIMER_INTF(t) tim[t][9]
#define TIMER_DMAINTEN(t) tim[t][10]
enum { SPI_CTL1_DMAREN=1,SPI_CTL1_DMATEN=2,
       DMA_PERIPHERAL_WIDTH_16BIT=256,DMA_MEMORY_WIDTH_16BIT=1024,DMA_PRIORITY_HIGH=8192,
       DMA_PERIPHERAL_WIDTH_32BIT=512,DMA_MEMORY_WIDTH_32BIT=2048,DMA_CHXCTL_CMEN=32,
       DMA_CHXCTL_CHEN=1,DMA_CHXCTL_MNAGA=128,
       DMA_CHXCTL_DIR=16,SPI_STAT_RBNE=1,SPI_STAT_TRANS=2,SPI_STAT_CONFERR=4,SPI_STAT_RXORERR=8,
       TIMER_INTF_CH1IF=4,TIMER_INTF_CH2IF=8,TIMER_INTF_CH3IF=16,
       TIMER_DMAINTEN_CH1IE=4,TIMER_DMAINTEN_CH2IE=8,TIMER_DMAINTEN_CH3IE=16,
       TIMER_DMAINTEN_CH1DEN=1024,TIMER_DMAINTEN_CH2DEN=2048,TIMER_SWEVG_UPG=1,
       TIMER_SMCFG_TRGSEL_ITI0=0,TIMER_SLAVE_MODE_EVENT=6 };
#define __DMB() ((void)0)
#define timer_deinit(x) ((void)(x))
#define rcu_periph_clock_enable(x) ((void)(x))
#define NVIC_ClearPendingIRQ(x) ((void)(x))
#define NVIC_EnableIRQ(x) ((void)(x))
#define NVIC_SetPriority(x,y) assert((y)==1)
#include "kth_dma.h"
static kth_sample_t sample;
static void complete(unsigned i,unsigned value)
{
    unsigned bus=i==KTH_C, rx=1-bus;
    assert(spi_ctl[bus]==3 && ma[bus][rx]==(uintptr_t)words[i]);
    assert(count[bus][rx]==2 && count[bus][rx+1]==2);
    assert(pa[bus][rx]==(uintptr_t)&spi_data[bus] && pa[bus][rx+1]==pa[bus][rx]);
    assert(ma[bus][rx+1]==(uintptr_t)&zero_word);
    words[i][0]=value>>16;
    words[i][1]=value;
    count[bus][rx]=count[bus][rx+1]=0;
    mock_flags[bus]=0x22u<<(4*rx);
}
static void tick(unsigned k,unsigned corrupt,unsigned late,unsigned error)
{
    mock_flags[0]=mock_flags[1]=0;
    for(unsigned slot=0;slot<SLOTS;++slot) {
        for(unsigned port=0;port<2;++port){
            unsigned n=3+port;
            assert(count[0][n]==24 && pa[0][n]==(uintptr_t)&bop[port]);
            uint32_t v=((const uint32_t*)ma[0][n])[slot];
            gpio[port]=(gpio[port]|(v&65535))&~(v>>16);
        }
        assert(gpio[0]&(GPIO_PIN_4|GPIO_PIN_15));
        if (!GD_KTH_ENABLE_A) assert(gpio[0]&GPIO_PIN_4);
        if(slot==A_SLOT){
            TIMER_CNT(0)=TIMER_CH1CV(0)+40;
            TIMER_INTF(0)=4;
            TIMER2_IRQHandler();
            if (GD_KTH_ENABLE_A) complete(KTH_A,frame(k));
            else assert(!spi_ctl[0]);
            complete(KTH_C,frame(k+2));
        }
        if(slot==B_SLOT){
            TIMER_CNT(0)=TIMER_CH2CV(0)+(late?600:50);
            TIMER_INTF(0)=8;
            TIMER2_IRQHandler();
            if(!late) complete(KTH_B,frame(k+1)^corrupt);
            else assert(!spi_ctl[0]);
            if(error) mock_flags[0]|=0x80;
        }
        if(slot==B_SLOT+WIDTH){
            assert(gpio[0]==(GPIO_PIN_4|GPIO_PIN_15) && gpio[1]==GPIO_PIN_6);
            TIMER_CNT(0)=FINISH;
            TIMER_INTF(0)=16;
            TIMER2_IRQHandler();
        }
    }
    mock_flags[0]|=0x22000;
    kth_dma_take(&sample);
    assert(!spi_ctl[0] && !spi_ctl[1]);
}
static void test_dma(void)
{
    gpio[0]=GPIO_PIN_4|GPIO_PIN_15;
    gpio[1]=GPIO_PIN_6;
    assert(AUX_AT==8200 && FINISH==10700);
    kth_dma_init();
    const unsigned mask=GD_KTH_ENABLE_A?7:6, no_b=mask&~2u;
    tick(0,1,0,0);
    assert(sample.usable==no_b && sample.valid==no_b);
    for(unsigned i=1;i<=300;i++){
        tick(i,0,0,0);
        assert(sample.sequence==i+1 && sample.valid==mask && sample.usable==mask);
        for(unsigned j=GD_KTH_ENABLE_A?0:1;j<3;j++) assert(sample.channel[j].raw==i+j);
    }
    uint32_t last=sample.channel[1].last_good_cycles;
    tick(301,1,0,0);
    assert(sample.valid==no_b && sample.usable==mask && sample.channel[1].raw==301);
    assert(sample.channel[1].last_good_cycles==last);
    tick(302,1,0,0);
    assert(sample.usable==no_b && sample.channel[1].crc_errors==3);
    tick(303,0,0,0);
    assert(sample.valid==mask && sample.channel[1].raw==304);
    tick(304,0,1,0);
    assert(kth_late[1]==1 && sample.valid==no_b && sample.usable==mask);
    tick(305,0,0,1);
    assert(sample.usable==no_b && kth_missed[1]==2);
    tick(306,0,0,0);
    assert(sample.valid==mask);
    mock_flags[0]=0;
    kth_dma_take(&sample);
    assert(!sample.valid && sample.usable==mask && kth_cs_errors==1);
    kth_dma_take(&sample);
    assert(!sample.usable);
    tick(307,0,0,0);
    assert(sample.valid==mask);
    if (!GD_KTH_ENABLE_A) assert(sample.channel[0].status==KTH_DISABLED && !sample.channel[0].timeout && !kth_missed[0]);
    kth_dma_abort();
    assert(!mock_ctl[0][3] && !mock_ctl[0][4] && !spi_ctl[0] && !spi_ctl[1]);
}
