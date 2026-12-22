#pragma once
// GD32C10x DMA request mapping. DMA0 CH0 stays dedicated to ADC0.
// SPI0: DMA0 CH1/2, SPI2: DMA1 CH0/1. RX then TX in each pair.
typedef struct { uint32_t dma, rx, spi; } lane_t;
static const lane_t primary = {DMA0, 1, SPI0}, secondary = {DMA1, 0, SPI2};
static volatile uint16_t words[KTH_COUNT][2];
static uint16_t zero_word;
static uint32_t start_cycles[KTH_COUNT];
static volatile unsigned pending;
static volatile bool cancelled; // deadline IRQ can preempt a pending-mask update
enum { ALL_PENDING = (1u << KTH_COUNT) - 1u };

static void release_cs(unsigned i)
{
    GPIO_BOP(devices[i].port) = devices[i].cs;
}

static void lane_stop(const lane_t *l)
{
    SPI_CTL1(l->spi) &= ~(SPI_CTL1_DMAREN | SPI_CTL1_DMATEN);
    DMA_CHCTL(l->dma,l->rx+1) = 0;
    DMA_CHCTL(l->dma,l->rx) = 0;
    DMA_INTC(l->dma) = 0xffu << (4*l->rx);
}

void kth_dma_abort(void)
{
    cancelled = true;
    pending = 0;
    gap_cancel();
    lane_stop(&primary);
    lane_stop(&secondary);
    for (unsigned i=0; i<KTH_COUNT; ++i) release_cs(i);
}

void kth_dma_init(void)
{
    gap_init();
    rcu_periph_clock_enable(RCU_DMA0);
    rcu_periph_clock_enable(RCU_DMA1);
    kth_dma_abort();
    const IRQn_Type irq[] = {DMA0_Channel1_IRQn,DMA0_Channel2_IRQn,
                             DMA1_Channel0_IRQn,DMA1_Channel1_IRQn};
    for (unsigned i=0; i<4; ++i) {
        NVIC_ClearPendingIRQ(irq[i]);
        NVIC_SetPriority(irq[i],1);
        NVIC_EnableIRQ(irq[i]);
    }
}

static void launch(const lane_t *l, unsigned i)
{
    const unsigned rx=l->rx, tx=rx+1;
    const uint32_t dma=l->dma;
    const uint32_t ctl=DMA_PERIPHERAL_WIDTH_16BIT | DMA_MEMORY_WIDTH_16BIT |
                       DMA_PRIORITY_HIGH | DMA_CHXCTL_ERRIE | DMA_CHXCTL_CHEN;
    DMA_CHPADDR(dma,rx) = DMA_CHPADDR(dma,tx) = (uintptr_t)&SPI_DATA(l->spi);
    DMA_CHMADDR(dma,rx) = (uintptr_t)words[i];
    DMA_CHMADDR(dma,tx) = (uintptr_t)&zero_word;
    DMA_CHCNT(dma,rx) = DMA_CHCNT(dma,tx) = 2;
    DMA_CHCTL(dma,rx) = ctl | DMA_CHXCTL_MNAGA | DMA_CHXCTL_FTFIE;
    DMA_CHCTL(dma,tx) = ctl | DMA_CHXCTL_DIR;
    if (cancelled) return;
    GPIO_BC(devices[i].port) = devices[i].cs;
    interval();
    if (cancelled) return;
    start_cycles[i] = kth_cycles();
    SPI_CTL1(l->spi) |= SPI_CTL1_DMAREN;
    SPI_CTL1(l->spi) |= SPI_CTL1_DMATEN;
}

static void fail_frame(void)
{
    kth_dma_abort();
    gd_encoder_done(false);
}

void kth_dma_start(void)
{
    const unsigned bad=SPI_STAT_RBNE | SPI_STAT_TRANS | SPI_STAT_CONFERR | SPI_STAT_RXORERR;
    if (pending || ((SPI_STAT(SPI0) | SPI_STAT(SPI2)) & bad)) {
        fail_frame();
        return;
    }
    cancelled = false;
    pending = ALL_PENDING;
    launch(&primary,KTH_A);
    launch(&secondary,KTH_C);
}

// RX completion means both halfwords arrived. Allow the final clock to idle
// before releasing CS. All DMA handlers and the launch IRQ serialize at level 1.
static void finish_lane(const lane_t *l, unsigned i)
{
    const unsigned flags = (DMA_INTF(l->dma) >> (4*l->rx)) & 0xffu;
    if (!pending) return;
    if (flags & (DMA_FLAG_ERR | (DMA_FLAG_ERR<<4))) {
        fail_frame();
        return;
    }
    if (!(flags & DMA_FLAG_FTF)) return;
    if (!(pending & (1u<<i)) || !(flags & (DMA_FLAG_FTF<<4)) ||
        DMA_CHCNT(l->dma,l->rx) || DMA_CHCNT(l->dma,l->rx+1)) {
        fail_frame();
        return;
    }
    lane_stop(l);
    interval();
    if (SPI_STAT(l->spi) & (SPI_STAT_TRANS | SPI_STAT_CONFERR | SPI_STAT_RXORERR | SPI_STAT_RBNE)) {
        fail_frame();
        return;
    }
    release_cs(i);
    pending &= ~(1u<<i);
    if (cancelled) {
        pending = 0;
        return;
    }
    if (i==KTH_A && pending) {
        gap_start();
        if (cancelled) gap_cancel();
    } else if (!pending) {
        __DMB();
        gd_encoder_done(true);
    }
}

void TIMER5_IRQHandler(void)
{
    if (!gap_elapsed() || cancelled || (pending & 3u) != (1u<<KTH_B)) return;
    launch(&primary,KTH_B);
    if (cancelled) kth_dma_abort();
}

void DMA0_Channel1_IRQHandler(void) { finish_lane(&primary,(pending & 1u) ? KTH_A : KTH_B); }
void DMA1_Channel0_IRQHandler(void) { finish_lane(&secondary,KTH_C); }
void DMA0_Channel2_IRQHandler(void) { if (pending) fail_frame(); }
void DMA1_Channel1_IRQHandler(void) { if (pending) fail_frame(); }

void kth_dma_publish(kth_sample_t *sample)
{
    kth_decode(sample, words, start_cycles);
}
