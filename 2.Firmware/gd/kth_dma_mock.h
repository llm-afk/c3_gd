// Host-side register model. Exercise the production ISR paths without hardware.
#include <string.h>
enum { DMA0, DMA1, SPI0=0, SPI2=1, RCU_DMA0=0, RCU_DMA1=1,
       DMA0_Channel1_IRQn=12,DMA0_Channel2_IRQn=13,DMA1_Channel0_IRQn=56,DMA1_Channel1_IRQn=57 };
typedef unsigned IRQn_Type;
static unsigned spi_ctl[2], spi_stat[2], spi_data[2], mock_flags[2], clear[2], cs_hi[3], cs_lo[3];
static uintptr_t pa[2][3],ma[2][3],count[2][3],mock_ctl[2][3];
static const struct { unsigned port,cs; } devices[]={{0,1},{1,2},{2,4}};
#define GPIO_BOP(p) cs_hi[p]
#define GPIO_BC(p) cs_lo[p]
#define SPI_CTL1(p) spi_ctl[p]
#define SPI_STAT(p) spi_stat[p]
#define SPI_DATA(p) spi_data[p]
#define DMA_INTF(p) mock_flags[p]
#define DMA_INTC(p) clear[p]
#define DMA_CHCTL(p,c) mock_ctl[p][c]
#define DMA_CHCNT(p,c) count[p][c]
#define DMA_CHMADDR(p,c) ma[p][c]
#define DMA_CHPADDR(p,c) pa[p][c]
enum { SPI_CTL1_DMAREN=1,SPI_CTL1_DMATEN=2,DMA_FLAG_ERR=8,DMA_FLAG_FTF=2,
       DMA_PERIPHERAL_WIDTH_16BIT=256,DMA_MEMORY_WIDTH_16BIT=1024,DMA_PRIORITY_HIGH=8192,
       DMA_CHXCTL_ERRIE=8,DMA_CHXCTL_CHEN=1,DMA_CHXCTL_MNAGA=128,DMA_CHXCTL_FTFIE=2,
       DMA_CHXCTL_DIR=16,SPI_STAT_RBNE=1,SPI_STAT_TRANS=2,SPI_STAT_CONFERR=4,SPI_STAT_RXORERR=8 };
#define __DMB() ((void)0)
static unsigned cancel_at;
static void interval(void) { if (cancel_at && !--cancel_at) kth_dma_abort(); }
#define rcu_periph_clock_enable(x) ((void)(x))
#define NVIC_ClearPendingIRQ(x) ((void)(x))
#define NVIC_EnableIRQ(x) ((void)(x))
#define NVIC_SetPriority(x,y) assert((y)==1)
static bool gap;
static void gap_init(void) { gap=false; }
static void gap_cancel(void) { gap=false; }
static void gap_start(void) { gap=true; interval(); }
static bool gap_elapsed(void) { bool was=gap; gap=false; return was; }
#include "kth_dma.h"
static kth_sample_t sample;
static unsigned failed;
void gd_encoder_done(bool ok)
{
    if (!ok) { ++failed; return; }
    assert(!pending && !spi_ctl[0] && !spi_ctl[1]);
    kth_dma_publish(&sample);
}
static void complete(unsigned i, unsigned value)
{
    unsigned bus=i==KTH_C, rx=1-bus;
    assert(spi_ctl[bus]==3 && ma[bus][rx]==(uintptr_t)words[i]);
    assert(count[bus][rx]==2 && count[bus][rx+1]==2);
    assert(ma[bus][rx+1]==(uintptr_t)&zero_word && cs_lo[i]==(1u<<i));
    words[i][0]=value>>16;
    words[i][1]=value;
    count[bus][rx]=count[bus][rx+1]=0;
    mock_flags[bus]=0x22u<<(4*rx);
    if (bus) DMA1_Channel0_IRQHandler(); else DMA0_Channel1_IRQHandler();
    mock_flags[bus]=0;
    assert(clear[bus]==(0xffu<<(4*rx)) && cs_hi[i]==(1u<<i));
}
static void test_dma(void)
{
    kth_dma_init();
    for (unsigned k=0;k<300;k++) {
        memset(cs_hi,0,sizeof cs_hi);
        memset(cs_lo,0,sizeof cs_lo);
        kth_dma_start();
        assert(spi_ctl[0]==3 && spi_ctl[1]==3 && !cs_lo[KTH_B]);
        if (k%3==0) complete(KTH_C,frame(k+2));
        complete(KTH_A,frame(k));
        assert(gap && !cs_lo[KTH_B] && !spi_ctl[0]);
        TIMER5_IRQHandler();
        assert(cs_lo[KTH_B] && cs_hi[KTH_A] && sample.sequence==k);
        if (k%3==1) complete(KTH_C,frame(k+2));
        complete(KTH_B,frame(k+1));
        if (k%3==2) { assert(sample.sequence==k); complete(KTH_C,frame(k+2)); }
        assert(sample.sequence==k+1 && sample.valid==7);
        for (unsigned j=0;j<3;j++) assert(sample.channel[j].raw==k+j);
    }
    kth_dma_start();
    complete(KTH_A,frame(1));
    TIMER5_IRQHandler();
    complete(KTH_B,frame(2)^1);
    complete(KTH_C,frame(3));
    assert(sample.valid==5 && sample.channel[1].crc_errors==1);
    kth_dma_start();
    kth_dma_abort();
    DMA0_Channel1_IRQHandler();
    DMA1_Channel0_IRQHandler();
    assert(!pending && sample.sequence==301 && !failed);
    kth_dma_start();
    mock_flags[0]=0x80;
    DMA0_Channel1_IRQHandler();
    mock_flags[0]=0;
    assert(!pending && failed==1 && !spi_ctl[0] && !spi_ctl[1]);
    kth_dma_start();
    DMA1_Channel1_IRQHandler();
    assert(failed==2 && !pending && sample.sequence==301);
    kth_dma_start();
    kth_dma_start();
    assert(failed==3 && !pending && sample.sequence==301);
    for (unsigned k=1;k<=3;k++) {
        kth_dma_start();
        cancel_at=k; // A hold, A-to-B spacing, B setup
        complete(KTH_A,frame(4));
        TIMER5_IRQHandler();
        assert(!gap);
        assert(!pending && !spi_ctl[0] && !spi_ctl[1] && sample.sequence==301);
        assert(!mock_ctl[0][1] && !mock_ctl[0][2] && !mock_ctl[1][0] && !mock_ctl[1][1]);
    }
}
