#include "n32h47x_48x_cfg.h"
#include "n32h47x_48x_comp.h"
#include "axis.h"
#include "encoder_input.h"
#include "n32h47x_48x_conf.h"
#include "sys_led.h"
#include "com_can.h"
#include <math.h>
#include <stdbool.h>
#include <stddef.h>

#if C3_ENCODER_LAYOUT != C3_PRIMARY_SINGLE
#error "C3 V100 has one primary SPI channel. Port both off-axis inputs and fusion before selecting layout 2."
#endif

/* DMA rank order: A / bus voltage / NTC1, B / NTC2, C. */
volatile uint16_t analog_adc1[3], analog_adc2[2], analog_adc3[1];
volatile uint16_t encoder_main_rx[4], encoder_aux_rx[4];
/* Actual KTH7115 axis register values, or 0xff if readback failed. */
static volatile uint8_t encoder_main_axis, encoder_aux_axis;

static void status_led_on(void)
{
    GPIO_SetBits(GPIOB, GPIO_PIN_9);
}

static void status_led_off(void)
{
    GPIO_ResetBits(GPIOB, GPIO_PIN_9);
}

const sys_led_ops_t sys_led_ops = {
    .on = status_led_on,
    .off = status_led_off,
};

static void init_pins(void)
{
    GPIO_InitType io;
    GPIO_InitStruct(&io);
    io.GPIO_Mode = GPIO_MODE_ANALOG;
    io.GPIO_Pull = GPIO_NO_PULL;
    io.Pin = GPIO_PIN_0 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7;
    GPIO_InitPeripheral(GPIOA, &io);
    io.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2;
    GPIO_InitPeripheral(GPIOB, &io);
    io.Pin = GPIO_PIN_4;
    GPIO_InitPeripheral(GPIOC, &io);

    io.GPIO_Mode = GPIO_MODE_AF_PP;
    io.GPIO_Current = GPIO_DS_2mA;
    io.GPIO_Slew_Rate = GPIO_SLEW_RATE_SLOW;
    io.GPIO_Alternate = GPIO_AF3;
    io.Pin = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10;
    GPIO_InitPeripheral(GPIOA, &io);
    io.GPIO_Alternate = GPIO_AF5;
    io.Pin = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
    GPIO_InitPeripheral(GPIOB, &io);

    GPIO_ConfigPinRemap(0, 0, GPIO_RMP_SWJ_SWD);

    /* Preload inactive chip selects and turn the LED off before driving the pins. */
    GPIO_SetBits(GPIOB, GPIO_PIN_7);
    GPIO_SetBits(GPIOA, GPIO_PIN_15);
    status_led_off();
    io.GPIO_Mode = GPIO_MODE_OUTPUT_PP;
    io.GPIO_Alternate = GPIO_NO_AF;
    io.Pin = GPIO_PIN_7 | GPIO_PIN_9;
    GPIO_InitPeripheral(GPIOB, &io);
    io.Pin = GPIO_PIN_15;
    GPIO_InitPeripheral(GPIOA, &io);

    io.GPIO_Mode = GPIO_MODE_AF_PP;
    io.GPIO_Alternate = GPIO_AF2;
    io.Pin = GPIO_PIN_3 | GPIO_PIN_5;
    GPIO_InitPeripheral(GPIOB, &io);
    io.GPIO_Alternate = GPIO_AF1;
    io.Pin = GPIO_PIN_10;
    GPIO_InitPeripheral(GPIOC, &io);
    io.GPIO_Alternate = GPIO_AF12;
    io.Pin = GPIO_PIN_1;
    GPIO_InitPeripheral(GPIOA, &io);
    io.GPIO_Alternate = GPIO_AF25;
    io.Pin = GPIO_PIN_13;
    GPIO_InitPeripheral(GPIOC, &io);

    io.GPIO_Mode = GPIO_MODE_INPUT;
    io.GPIO_Pull = GPIO_PULL_DOWN;
    io.GPIO_Alternate = GPIO_AF2;
    io.Pin = GPIO_PIN_4;
    GPIO_InitPeripheral(GPIOB, &io);
    io.GPIO_Alternate = GPIO_AF1;
    io.Pin = GPIO_PIN_11;
    GPIO_InitPeripheral(GPIOC, &io);
    io.GPIO_Pull = GPIO_PULL_UP;
    io.GPIO_Alternate = GPIO_AF26;
    io.Pin = GPIO_PIN_14;
    GPIO_InitPeripheral(GPIOC, &io);
}

static void encoder_spi_delay(unsigned blocks)
{
    while (blocks-- != 0u) {
        __ASM volatile(".rept 32\n\tnop\n\t.endr" ::: "memory");
    }
}

static bool encoder_spi_wait(SPI_Module *spi, uint16_t flag, FlagStatus state)
{
    unsigned timeout = 20000;
    while (SPI_I2S_GetStatus(spi, flag) != state) {
        if (--timeout == 0u) return false;
    }
    return true;
}

static uint32_t encoder_spi_frame(SPI_Module *spi, GPIO_Module *port, uint16_t pin,
                                  uint32_t command)
{
    uint32_t reply = 0;
    bool complete = true;
    GPIO_ResetBits(port, pin);
    encoder_spi_delay(1);
    unsigned bytes = 4;
    while (bytes-- != 0u) {
        if (!encoder_spi_wait(spi, SPI_STS_TE, SET)) {
            complete = false;
            break;
        }
        SPI_I2S_TransmitData(spi, (uint8_t)(command >> 24));
        command <<= 8;
        if (!encoder_spi_wait(spi, SPI_STS_RNE, SET)) {
            complete = false;
            break;
        }
        reply = (reply << 8) | (uint8_t)SPI_I2S_ReceiveData(spi);
    }
    const bool idle = encoder_spi_wait(spi, SPI_STS_BUSY, RESET);
    encoder_spi_delay(1);
    GPIO_SetBits(port, pin);
    encoder_spi_delay(1);
    return complete && idle ? reply : UINT32_MAX;
}

static uint8_t encoder_read_reg(SPI_Module *spi, GPIO_Module *port, uint16_t pin, uint8_t reg)
{
    const uint32_t reply = encoder_spi_frame(spi, port, pin, 0x11000000u | ((uint32_t)reg << 16));
    const uint8_t value = (uint8_t)(reply >> 8);
    uint8_t crc = value;
    unsigned bits = 8;
    while (bits-- != 0u) {
        crc = (uint8_t)((crc << 1) ^ ((crc & 0x80u) ? 0x07u : 0u));
    }
    return (reply >> 16) == 0 && (uint8_t)(crc ^ 0x55u) == (uint8_t)reply ? value : UINT8_MAX;
}

static uint8_t encoder_configure(SPI_Module *spi, GPIO_Module *port, uint16_t pin)
{
    /* Volatile settings only. Preserve the reserved bit in RAM_HYS[14:8]. */
    const uint8_t hys_high = encoder_read_reg(spi, port, pin, 0x07u);
    if (encoder_spi_frame(spi, port, pin, 0x20240101u) != UINT32_MAX) {
        (void)encoder_spi_frame(spi, port, pin, 0x33190800u);  /* 4Z */
        (void)encoder_spi_frame(spi, port, pin, 0x330D6600u);  /* FW = 0x66 */
        (void)encoder_spi_frame(spi, port, pin, 0x33060000u);  /* RAM_HYS[7:0] = 0 */
        if (hys_high != UINT8_MAX && (hys_high & 0x7Fu) != 0u) {
            (void)encoder_spi_frame(spi, port, pin, 0x33070000u | ((hys_high & 0x80u) << 8));
        }
    }
    (void)encoder_spi_frame(spi, port, pin, 0x20241231u);
    return encoder_read_reg(spi, port, pin, 0x19u);
}

static void init_encoder_spi(void)
{
    SPI_InitType cfg;
    SPI_InitStruct(&cfg);
    cfg.DataDirection = SPI_DIR_DOUBLELINE_FULLDUPLEX;
    cfg.SpiMode = SPI_MODE_MASTER;
    cfg.DataLen = SPI_DATA_SIZE_8BITS;
    cfg.CLKPOL = SPI_CLKPOL_HIGH;
    cfg.CLKPHA = SPI_CLKPHA_SECOND_EDGE;
    cfg.NSS = SPI_NSS_SOFT;
    cfg.BaudRatePres = SPI_BR_PRESCALER_64;
    cfg.FirstBit = SPI_FB_MSB;
    SPI_Init(SPI1, &cfg);
    SPI_Init(SPI3, &cfg);
    SPI_Enable(SPI1, ENABLE);
    SPI_Enable(SPI3, ENABLE);

    /* Allow at least 20 ms for encoder power-up before the first SPI frame. */
    encoder_spi_delay(SystemCoreClock / (50u * 32u));
    encoder_main_axis = encoder_configure(SPI1, GPIOB, GPIO_PIN_7);
    encoder_aux_axis = encoder_configure(SPI3, GPIOA, GPIO_PIN_15);

    SPI_Enable(SPI1, DISABLE);
    SPI_Enable(SPI3, DISABLE);
    /* Start the 16-bit DMA stream with clean SPI/FIFO state after byte transactions. */
    SPI_I2S_DeInit(SPI1);
    SPI_I2S_DeInit(SPI3);
    cfg.DataLen = SPI_DATA_SIZE_16BITS;
    cfg.BaudRatePres = SPI_BR_PRESCALER_16;
    SPI_Init(SPI1, &cfg);
    SPI_Init(SPI3, &cfg);
    SPI_Enable(SPI1, ENABLE);
    SPI_Enable(SPI3, ENABLE);
}

static void init_encoder_dma(TIM_Module *timer, SPI_Module *spi, GPIO_Module *port,
                             const uint16_t compare_ticks[4],
                             uint32_t *cs_pin, DMA_ChannelType *const channels[5],
                             const uint32_t requests[5], volatile uint16_t rx[4])
{
    static uint16_t angle_command;
    const uint32_t destinations[] = {
        (uint32_t)&port->PBC, (uint32_t)&spi->DAT,
        (uint32_t)&spi->DAT, (uint32_t)&port->PBSC,
    };
    DMA_InitType dma;
    DMA_StructInit(&dma);
    dma.Direction = DMA_DIR_PERIPH_DST;
    dma.BufSize = 1;
    dma.CircularMode = DMA_MODE_CIRCULAR;
    dma.Priority = DMA_PRIORITY_MEDIUM;

    unsigned step = 0;
    while (step < sizeof destinations / sizeof destinations[0]) {
        const bool is_cs = step == 0 || step == 3;
        dma.PeriphAddr = destinations[step];
        dma.MemAddr = is_cs ? (uint32_t)cs_pin : (uint32_t)&angle_command;
        dma.PeriphDataSize = is_cs ? DMA_PERIPH_DATA_WIDTH_WORD : DMA_PERIPH_DATA_WIDTH_HALFWORD;
        dma.MemDataSize = is_cs ? DMA_MEM_DATA_WIDTH_WORD : DMA_MEM_DATA_WIDTH_HALFWORD;
        DMA_Init(channels[step], &dma);
        DMA_RequestRemap(requests[step], channels[step], ENABLE);
        DMA_EnableChannel(channels[step], ENABLE);
        ++step;
    }
    dma.Direction = DMA_DIR_PERIPH_SRC;
    dma.PeriphAddr = (uint32_t)&spi->DAT;
    dma.MemAddr = (uint32_t)rx;
    dma.BufSize = 4;
    dma.PeriphDataSize = DMA_PERIPH_DATA_WIDTH_HALFWORD;
    dma.MemDataSize = DMA_MEM_DATA_WIDTH_HALFWORD;
    dma.MemoryInc = DMA_MEM_INC_ENABLE;
    DMA_Init(channels[4], &dma);
    DMA_RequestRemap(requests[4], channels[4], ENABLE);
    DMA_EnableChannel(channels[4], ENABLE);
    SPI_I2S_EnableDma(spi, SPI_I2S_DMA_RX, ENABLE);

    TIM_TimeBaseInitType base;
    TIM_InitTimBaseStruct(&base);
    base.Prescaler = 0;
    base.Period = 2 * PWM_HALF_PERIOD_TICKS - 1;
    TIM_InitTimeBase(timer, &base);
    OCInitType oc;
    TIM_InitOcStruct(&oc);
    oc.Pulse = compare_ticks[0];  /* CS low */
    TIM_InitOc1(timer, &oc);
    oc.Pulse = compare_ticks[1];  /* First word */
    TIM_InitOc2(timer, &oc);
    oc.Pulse = compare_ticks[2];  /* Second word */
    TIM_InitOc3(timer, &oc);
    oc.Pulse = compare_ticks[3];  /* CS high */
    TIM_InitOc4(timer, &oc);
    TIM_EnableDma(timer, TIM_DMA_CC1 | TIM_DMA_CC2 | TIM_DMA_CC3 | TIM_DMA_CC4, ENABLE);
}

static void init_encoder_sampling(void)
{
    static uint32_t main_cs_pin = GPIO_PIN_7;
    static uint32_t aux_cs_pin = GPIO_PIN_15;
    static DMA_ChannelType *const main_dma[] = {
        DMA2_CH1, DMA2_CH2, DMA2_CH3, DMA2_CH4, DMA2_CH5,
    };
    static DMA_ChannelType *const aux_dma[] = {
        DMA2_CH6, DMA2_CH7, DMA2_CH8, DMA1_CH4, DMA1_CH5,
    };
    static const uint32_t main_requests[] = {
        DMA_REMAP_GTIM1_CH1, DMA_REMAP_GTIM1_CH2, DMA_REMAP_GTIM1_CH3,
        DMA_REMAP_GTIM1_CH4, DMA_REMAP_SPI1_RX,
    };
    static const uint32_t aux_requests[] = {
        DMA_REMAP_GTIM2_CH1, DMA_REMAP_GTIM2_CH2, DMA_REMAP_GTIM2_CH3,
        DMA_REMAP_GTIM2_CH4, DMA_REMAP_SPI3_I2S3_RX,
    };
    /* 200 MHz, 10000 ticks per PWM period. Offset SPI3 by 0.20 us to
       stagger DMA requests while keeping the same word/CS spacing. */
    static const uint16_t main_compare[] = {8100, 8200, 8770, 9410};
    static const uint16_t aux_compare[]  = {8140, 8240, 8810, 9450};
    init_encoder_dma(GTIM1, SPI1, GPIOB, main_compare, &main_cs_pin,
                     main_dma, main_requests, encoder_main_rx);
    init_encoder_dma(GTIM2, SPI3, GPIOA, aux_compare, &aux_cs_pin,
                     aux_dma, aux_requests, encoder_aux_rx);

    /* Reset both encoder timers at each ATIM1 PWM crest. */
    TIM_SelectInputTrig(GTIM1, TIM_TRIG_SEL_IN_TR0);
    TIM_SelectSlaveMode(GTIM1, TIM_SLAVE_MODE_RESET);
    TIM_SelectInputTrig(GTIM2, TIM_TRIG_SEL_IN_TR0);
    TIM_SelectSlaveMode(GTIM2, TIM_SLAVE_MODE_RESET);
}

static uint8_t encoder_crc_byte(uint8_t crc, uint8_t byte)
{
    crc ^= byte;
    for (unsigned i = 0; i < 8; ++i) {
        crc = (uint8_t)((crc << 1) ^ ((crc & 0x80u) ? 0x07u : 0u));
    }
    return crc;
}

/* 两路 SPI RX 都用各自 DMA 的通道 5。半传输和全传输各对应一帧。 */
static bool read_encoder_frame(DMA_Module *dma, DMA_ChannelType *channel,
                               const volatile uint16_t rx[4], uint16_t *raw)
{
    const uint32_t events = DMA_FLAG_HT5 | DMA_FLAG_TC5 | DMA_INT_ERR5;
    const uint32_t pending = dma->INTSTS & events;
    if (!pending) return false;

    DMA_ClearFlag(pending, dma);
    if (pending & DMA_INT_ERR5) return false;

    const uint32_t left = channel->TXNUM;
    const unsigned slot = (left == 1u || left == 2u) ? 0u : 2u;
    if (!(pending & (slot == 0u ? DMA_FLAG_HT5 : DMA_FLAG_TC5))) return false;

    const uint16_t hi = rx[slot];
    const uint16_t lo = rx[slot + 1u];
    if (channel->TXNUM != left || (dma->INTSTS & events)) return false;

    /* KTH7115 角度帧依次为 0、角度高字节、角度低字节、CRC。 */
    const uint8_t crc = encoder_crc_byte(encoder_crc_byte(0, (uint8_t)hi), (uint8_t)(lo >> 8));
    if ((hi >> 8) != 0u || (uint8_t)(crc ^ 0x55u) != (uint8_t)lo) return false;

    *raw = (uint16_t)((hi << 8) | (lo >> 8));
    return true;
}

static inline bool board_read_primary(uint16_t *raw)
{
    return read_encoder_frame(DMA2, DMA2_CH5, encoder_main_rx, raw);
}

static inline bool board_read_secondary(uint16_t *raw)
{
    return read_encoder_frame(DMA1, DMA1_CH5, encoder_aux_rx, raw);
}

static void read_enc(axis_encoder_fb_t *fb)
{
    static axis_encoder_fb_t last;
    encoder_input_read(&last);
    *fb = last;
}

static bool can_fifo_send(com_can_frame_t *frame)
{
    FDCAN_TxHeaderType header = {
        .IdType = FDCAN_STANDARD_ID,
        .ID = frame->can_id,
        .TxFrameType = FDCAN_DATA_FRAME,
        .DataLength = (uint32_t)frame->dlc << FDCAN_ELEMENT_DLC_OFFSET,
        .BitRateSwitch = FDCAN_BRS_ON,
        .FDFormat = FDCAN_FD_CAN,
    };
    return FDCAN_AddMsgToTxFifoQ(FDCAN1, &header, frame->data) == SUCCESS;
}

static void can_enable_rx_irq(void)
{
    __DMB();
    NVIC_EnableIRQ(FDCAN1_INT0_IRQn);
}

const com_can_ops_t com_can_ops = {
    .enable_rx_irq = can_enable_rx_irq,
    .send_fifo = can_fifo_send,
};

static void init_fdcan(void)
{
    enum { RX_FIFO_COUNT = 64, TX_FIFO_COUNT = 32 };
    static FDCAN_MsgRamType message_info;
    static uint32_t message_ram[1 + (RX_FIFO_COUNT + TX_FIFO_COUNT) * FDCAN_DATA_BYTES_64];
    FDCAN_InitType cfg = {
        .FrameFormat = FDCAN_FRAME_FD_BRS,
        .Mode = FDCAN_MODE_NORMAL,
        .Prescaler = 2,
        .SyncJumpWidth = 2,
        .TimeSeg1 = 16,
        .TimeSeg2 = 3,
        .DataPrescaler = 1,
        .DataSyncJumpWidth = 1,
        .DataTimeSeg1 = 7,
        .DataTimeSeg2 = 2,
        .MsgRamStrAddr = (uint32_t)message_ram,
        .StdFilterSize = 1,
        .RxFifo0Size = RX_FIFO_COUNT,
        .RxFifo0DataSize = FDCAN_DATA_BYTES_64,
        .RxFifo1DataSize = FDCAN_DATA_BYTES_8,
        .RxBufferDataSize = FDCAN_DATA_BYTES_8,
        .TxBufferDataSize = FDCAN_DATA_BYTES_64,
        .TxFifoQueueMode = FDCAN_TX_FIFO_MODE,
        .TxFifoQueueSize = TX_FIFO_COUNT,
        .pMsgInfo = &message_info,
        .AutoRetransmission = ENABLE,
    };
    if (FDCAN_Init(FDCAN1, &cfg) != SUCCESS) return;

    // FlashDB 已完成加载。硬件筛选和任务采用同一个上电节点号。
    const uint16_t node = com_can_node();
    FDCAN_FilterType filter = {
        .IdType = FDCAN_STANDARD_ID,
        .FilterType = FDCAN_FILTER_MASK,
        .FilterConfig = FDCAN_FILTER_TO_RXFIFO0,
        .FilterID1 = node,
        .FilterID2 = CAN_NODE_MASK, // Match only bits 6:0. Dispatch MsgID in the CAN task.
    };
    FDCAN_ConfigFilter(FDCAN1, &filter);
    FDCAN_ConfigGlobalFilter(FDCAN1, FDCAN_REJECT_STD, FDCAN_REJECT_EXT,
                             FDCAN_REJECT_STD_REMOTE, FDCAN_REJECT_EXT_REMOTE);
    FDCAN_ConfigFifoWatermark(FDCAN1, FDCAN_RX_FIFO0, 1);
    FDCAN_ConfigRxFifoMode(FDCAN1, FDCAN_RX_FIFO0, FDCAN_RX_FIFO_BLOCKING);
    FDCAN_ConfigTxDelayCompensation(FDCAN1, 4, 4);
    FDCAN_EnableTxDelayCompensation(FDCAN1);
    const uint32_t rx_irq = FDCAN_INT_RX_FIFO0_NEW_MESSAGE | FDCAN_INT_RX_FIFO0_MESSAGE_LOST;
    FDCAN_ClearFlag(FDCAN1, FDCAN_FLAG_RX_FIFO0_NEW_MESSAGE | FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST);
    FDCAN_ConfigIntLine(FDCAN1, rx_irq, FDCAN_INTERRUPT_LINE0);
    FDCAN_ActivateInt(FDCAN1, rx_irq, 0);
    NVIC_SetPriority(FDCAN1_INT0_IRQn, IRQ_PRIORITY_FDCAN);
    /* Enable RX interrupts in the CAN task once the scheduler is running. */
    FDCAN_Start(FDCAN1);
}

static void init_pga(PGAX pga, PGA_CTRL_VPSEL positive, PGA_CTRL_VMSEL negative)
{
    PGA_InitType cfg;
    PGA_StructInit(&cfg);
    cfg.DiffModeEn = ENABLE;
    cfg.Vpsel = positive;
    cfg.Vmsel = negative;
    cfg.Gain1 = PGA_CTRL_CH1GAIN_8_DIFF_16;
    PGA_Init(pga, &cfg);
    PGA_Enable(pga, PGA_Channel1, ENABLE);
    PGA_Enable(pga, PGA_Channel2, ENABLE);
}

static void init_debug_dacs(void)
{
    DAC_InitType cfg;
    DAC_StructInit(&cfg);
    cfg.DAC_OutputBuffer = ENABLE;
    DAC_ConfigClkPrescaler(DAC34, 119);
    cfg.DAC_ConnectOnChipPeripheral = DISABLE;
    cfg.DAC_ConnectExternalPin = ENABLE;
    cfg.DAC_TriggerEnable = ENABLE;
    cfg.DAC_Trigger = DAC_Trigger_ATIM1_TRGO;
    DAC_Init(DAC3, &cfg);
    DAC_Init(DAC4, &cfg);
    /* DAC_Init overwrites HFSEL. Apply the APB1 clock range after initialization. */
    DAC_SetHighFrequencyMode(DAC34, DAC_HIGH_FREQ_MODE_BELOW_160M);
    DAC_Enable(DAC3, ENABLE);
    DAC_Enable(DAC4, ENABLE);
}

static void init_timers(void)
{
    TIM_TimeBaseInitType base;
    TIM_InitTimBaseStruct(&base);
    base.Period = PWM_HALF_PERIOD_TICKS;
    base.CounterMode = TIM_CNT_MODE_CENTER_ALIGN1;
    base.RepetCnt = 0;
    TIM_InitTimeBase(ATIM1, &base);
    TIM_ConfigArPreload(ATIM1, ENABLE);
    OCInitType oc;
    TIM_InitOcStruct(&oc);
    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = 2500;
    oc.OutputState = TIM_OUTPUT_STATE_ENABLE;
    oc.OutputNState = TIM_OUTPUT_NSTATE_ENABLE;
    TIM_InitOc1(ATIM1, &oc);
    TIM_InitOc2(ATIM1, &oc);
    TIM_InitOc3(ATIM1, &oc);
    TIM_ConfigOc1Preload(ATIM1, TIM_OC_PRE_LOAD_ENABLE);
    TIM_ConfigOc2Preload(ATIM1, TIM_OC_PRE_LOAD_ENABLE);
    TIM_ConfigOc3Preload(ATIM1, TIM_OC_PRE_LOAD_ENABLE);
    TIM_SelectOutputTrig2(ATIM1, TIM_TRGO2_SRC_UPDATE);
    TIM_SelectOutputTrig(ATIM1, TIM_TRGO_SRC_UPDATE);
    TIM_BDTRInitType bdtr;
    TIM_InitBkdtStruct(&bdtr);
    bdtr.Break = TIM_BREAK_IN_ENABLE;
    bdtr.BreakPolarity = TIM_BREAK_POLARITY_HIGH;
    bdtr.AutomaticOutput = TIM_AUTO_OUTPUT_DISABLE;
    bdtr.OSSIState = TIM_OSSI_STATE_ENABLE;
    bdtr.DeadTime = 100;
    TIM_ConfigBkdt(ATIM1, &bdtr);
    TIM_EnableCtrlPwmOutputs(ATIM1, DISABLE);
    TIM_Enable(ATIM1, DISABLE);
    TIM_GenerateEvent(ATIM1, TIM_EVT_SRC_UPDATE);
    /* UG loads zero into the live repetition counter. Starting up from CNT=0,
       the first crest generates an update, then reloads one to skip each valley. */
    ATIM1->REPCNT = 1;
    TIM_ClearFlag(ATIM1, TIM_FLAG_UPDATE);
}

/* The differential ADC and each single-ended comparator have the same codes/A. */
#define ADC_VREF_V             3.3f
#define VBUS_DIVIDER_RATIO     31.0f
#define SHUNT_OHM              0.002f
#define CURRENT_INPUT_DIVIDER  0.5f
#define CURRENT_DIFF_GAIN      16.0f
#define CURRENT_CODES_PER_A    (SHUNT_OHM * CURRENT_INPUT_DIVIDER * CURRENT_DIFF_GAIN * 2048.0f / ADC_VREF_V)

/* Phase overcurrent: PGA P/N -> COMP1..6 -> ATIM1 BREAK.
   The six comparators share one active-high blanking signal, GTIM9_OC5. */
enum {
    GTIM9_TICKS_PER_US = 200,
    PWM_TICKS = 2 * PWM_HALF_PERIOD_TICKS,
    GTIM9_PERIOD_TICKS = 2 * PWM_TICKS, /* distinguish this crest from the next */
    BLANK_HALF_TICKS = 3 * GTIM9_TICKS_PER_US,
    BLANK_GAP_TICKS = GTIM9_TICKS_PER_US,
    NEUTRAL_EDGE = PWM_TICKS / 4,
    NEUTRAL_BLANK_END = NEUTRAL_EDGE + BLANK_HALF_TICKS,
    PWM_ENABLE_TICK = NEUTRAL_EDGE + 110, /* 中性换相后 0.55 µs */
    PWM_DEADLINE_TICKS = 4500, /* CC1 at crest + 22.5 us unless rescheduled */
    OC5_FORCE_LOW = 0x80,
    OC5_TOGGLE = 0x60,
    BLANK_EDGE_COUNT = 32
};
_Static_assert(PWM_TICKS * AXIS_FAST_HZ == SYSCLK_FREQ, "ADC/PWM and Axis clock mismatch");
_Static_assert(PWM_TICKS == 10000, "Recheck blanking deadlines for new PWM timing");

typedef struct {
    uint32_t cc4, cc5;
} blank_edge_t;

// Reserve one address bit for wrap: the 256-byte ring starts on a 512-byte
// boundary. Every cursor advance is < one ring, so clearing that bit suffices.
#define EDGE_BYTES (BLANK_EDGE_COUNT * sizeof(blank_edge_t))
_Static_assert((EDGE_BYTES & (EDGE_BYTES - 1u)) == 0, "DMA ring must be a power of two");
_Alignas(2 * EDGE_BYTES) static blank_edge_t edges[BLANK_EDGE_COUNT];
/* 写入和消费都在同一次 ADC DMA 中断内，避免读到上一拍的活动寄存器。 */
static struct {
    int a, b, c;
    bool pending;
} pwm;

static struct {
    unsigned tail;
    int last_end;        /* signed ticks relative to the next crest */
    bool started;     /* Only the first submission starts DMA. */
} blank;

static void init_comparator(COMPX comp, COMP_CTRL_INPSEL input, COMP_CTRL_INMSEL threshold,
                            uint32_t timer_route, uint32_t break_source)
{
    COMP_InitType cfg;
    COMP_StructInit(&cfg);
    cfg.InpSel = input;
    cfg.InmSel = threshold;
    cfg.Blking = COMP_CTRL_BLKING_GTIM9_OC5;
    cfg.FilterEn = ENABLE;
    cfg.SampWindow = 4;
    cfg.Threshold = 3;
    cfg.ClkPsc = 15;
    COMP_Init(comp, &cfg);
    COMP_OutToTimEnable(timer_route, ENABLE);
    TIM_BreakInputSourceEnable(ATIM1, break_source, TIM_BREAK_SOURCE_POLARITY_NONINVERT, ENABLE);
    COMP_Enable(comp, ENABLE);
}

static void init_break_sources(void)
{
    static const DACX channels[] = {DAC1, DAC2, DAC5, DAC6, DAC7, DAC8};
    const float delta = axis_cfg.hw_overcurrent_a * CURRENT_CODES_PER_A + 0.5f;
    /* Invalid settings select zero current instead of wrapping the 12-bit DAC. */
    const uint16_t threshold_code = 2048u + ((delta >= 1.0f && delta < 2048.0f) ? (uint16_t)delta : 0u);
    DAC_InitType cfg;
    DAC_StructInit(&cfg);
    cfg.DAC_ConnectOnChipPeripheral = ENABLE;
    cfg.DAC_OutputBuffer = ENABLE;
    DAC_ConfigClkPrescaler(DAC12, 119);
    DAC_ConfigClkPrescaler(DAC56, 31);
    DAC_ConfigClkPrescaler(DAC78, 31);
    for (unsigned i = 0; i < sizeof(channels) / sizeof(channels[0]); ++i) {
        DAC_Init(channels[i], &cfg);
        DAC_Enable(channels[i], ENABLE);
        DAC_SetData(channels[i], DAC_ALIGN_R_12BIT, threshold_code);
    }
    DAC_SetHighFrequencyMode(DAC12, DAC_HIGH_FREQ_MODE_BELOW_160M);

    init_comparator(COMP1, COMP1_CTRL_INPSEL_PGA1_IOUT_P, COMP1_CTRL_INMSEL_DAC1_IOUT,
                    COMP1_TIM_EN, TIM_BREAK_COMP1);
    init_comparator(COMP2, COMP2_CTRL_INPSEL_PGA1_IOUT_N, COMP2_CTRL_INMSEL_DAC2_IOUT,
                    COMP2_TIM_EN, TIM_BREAK_COMP2);
    init_comparator(COMP3, COMP3_CTRL_INPSEL_PGA2_IOUT_P, COMP3_CTRL_INMSEL_DAC5_IOUT,
                    COMP3_TIM_EN, TIM_BREAK_COMP3);
    init_comparator(COMP4, COMP4_CTRL_INPSEL_PGA2_IOUT_N, COMP4_CTRL_INMSEL_DAC6_IOUT,
                    COMP4_TIM_EN, TIM_BREAK_COMP4);
    init_comparator(COMP5, COMP5_CTRL_INPSEL_PGA3_IOUT_P, COMP5_CTRL_INMSEL_DAC7_IOUT,
                    COMP5_TIM_EN, TIM_BREAK_COMP5);
    init_comparator(COMP6, COMP6_CTRL_INPSEL_PGA3_IOUT_N, COMP6_CTRL_INMSEL_DAC8_IOUT,
                    COMP6_TIM_EN, TIM_BREAK_COMP6);
}

static void init_overcurrent(void)
{
    TIM_TimeBaseInitType timer;
    TIM_InitTimBaseStruct(&timer);
    timer.Period = GTIM9_PERIOD_TICKS - 1;
    timer.Prescaler = 0;
    TIM_InitTimeBase(GTIM9, &timer);
    GTIM9->CCMOD3 = OC5_FORCE_LOW;
    GTIM9->CCEN |= TIM_CCEN_CC4EN | TIM_CCEN_CC5EN;
    TIM_ConfigDma(GTIM9, TIM_DMABASE_CAPCMPDAT4, TIM_DMABURST_LENGTH_2TRANSFERS);
    TIM_SelectInputTrig(GTIM9, TIM_TRIG_SEL_IN_TR0);
    TIM_SelectSlaveMode(GTIM9, TIM_SLAVE_MODE_TRIG);
    TIM_EnableCtrlPwmOutputs(GTIM9, ENABLE);
    init_break_sources();

    /* CH5 toggles OC5. CH4 hits at the same count and loads both next targets. */
    DMA_InitType dma;
    DMA_StructInit(&dma);
    dma.Direction = DMA_DIR_PERIPH_DST;
    dma.CircularMode = DMA_MODE_CIRCULAR;
    dma.MemoryInc = DMA_MEM_INC_ENABLE;
    dma.Priority = DMA_PRIORITY_HIGH;
    dma.BufSize = 2 * BLANK_EDGE_COUNT;
    dma.MemAddr = (uint32_t)edges;
    dma.PeriphAddr = (uint32_t)&GTIM9->DADDR;
    dma.PeriphDataSize = DMA_PERIPH_DATA_WIDTH_WORD;
    dma.MemDataSize = DMA_MEM_DATA_WIDTH_WORD;
    DMA_Init(DMA1_CH6, &dma);
    DMA_RequestRemap(DMA_REMAP_GTIM9_CH4, DMA1_CH6, ENABLE);
    DMA_ClearFlag(DMA_FLAG_GL6, DMA1);
    DMA_ConfigInt(DMA1_CH6, DMA_INT_ERR, ENABLE);
    NVIC_SetPriority(DMA1_Channel6_IRQn, IRQ_PRIORITY_ADC_DMA);
    NVIC_SetPriority(GTIM9_IRQn, IRQ_PRIORITY_ADC_DMA);
    NVIC_EnableIRQ(DMA1_Channel6_IRQn);
    NVIC_EnableIRQ(GTIM9_IRQn);
}

static void stop_blanking(void)
{
    TIM_ConfigInt(GTIM9, TIM_INT_CC1, DISABLE);
    TIM_EnableDma(GTIM9, TIM_DMA_CC4, DISABLE);
    DMA_EnableChannel(DMA1_CH6, DISABLE);
    GTIM9->CCMOD3 = OC5_FORCE_LOW;
    pwm.pending = false;
    blank.started = false;
    blank.tail = 0;
}

static volatile axis_fault_t pwm_trip;

static axis_fault_t read_pwm_trip(void)
{
    if (pwm_trip) return pwm_trip;
    return (ATIM1->STS & TIM_FLAG_BREAK) ? AXIS_FAULT_BREAK : AXIS_FAULT_NONE;
}

static void pwm_abort(axis_fault_t cause)
{
    ATIM1->BKDT &= ~TIM_BKDT_MOEN;
    // 在软件触发 BREAK 之前记下首因，避免把 DMA/时序问题误报为硬件过流。
    if (!pwm_trip) {
        if (ATIM1->STS & TIM_FLAG_BREAK) pwm_trip = AXIS_FAULT_BREAK;
        else if (DMA1->INTSTS & DMA_INT_ERR6) pwm_trip = AXIS_FAULT_PWM_DMA;
        else if (blank.started && (GTIM9->STS & TIM_FLAG_CC1)) pwm_trip = AXIS_FAULT_PWM_DEADLINE;
        else pwm_trip = cause;
    }
    TIM_GenerateEvent(ATIM1, TIM_EVT_SRC_BREAK);
    stop_blanking();
}

void DMA1_Channel6_IRQHandler(void)
{
    if (DMA1->INTSTS & DMA_INT_ERR6) {
        pwm_abort(AXIS_FAULT_PWM_DMA);
        DMA_ClearFlag(DMA_FLAG_GL6, DMA1);
    }
}

void GTIM9_IRQHandler(void)
{
    if (GTIM9->STS & TIM_FLAG_CC1) {
        pwm_abort(AXIS_FAULT_PWM_DEADLINE);
        TIM_ClearFlag(GTIM9, TIM_FLAG_CC1);
    }
}

static inline void sort_pair(int *a, int *b)
{
    if (*a > *b) {
        int tmp = *a;
        *a = *b;
        *b = tmp;
    }
}

/* Absolute target in the two-period timer. Only the outer edges can wrap. */
static inline unsigned edge_time(int tick)
{
    if (tick < 0) return tick + GTIM9_PERIOD_TICKS;
    if (tick >= GTIM9_PERIOD_TICKS) return tick - GTIM9_PERIOD_TICKS;
    return tick;
}

static inline uintptr_t queue_edge(uintptr_t tail, unsigned tick)
{
    blank_edge_t *dst = (blank_edge_t *)tail;
    *dst = (blank_edge_t){tick, tick};
    return (tail + sizeof(*dst)) & ~(uintptr_t)EDGE_BYTES;
}

/* Retain two toggles only when the unblanked gap reaches BLANK_GAP_TICKS. */
static inline uintptr_t queue_gap(uintptr_t tail, int left, int right)
{
    if (right - left >= 2 * BLANK_HALF_TICKS + BLANK_GAP_TICKS) {
        tail = queue_edge(tail, left + BLANK_HALF_TICKS);
        tail = queue_edge(tail, right - BLANK_HALF_TICKS);
    }
    return tail;
}

/* Sorted CCRs give six switching instants around the valley:
   mid-c, mid-b, mid-a, mid+a, mid+b, mid+c. Merge across crests too. */
static void prepare_blanking(int crest, int a, int b, int c)
{
    sort_pair(&a, &b);
    sort_pair(&b, &c);
    sort_pair(&a, &b);
    const int mid = crest + PWM_HALF_PERIOD_TICKS;
    const int start = PWM_HALF_PERIOD_TICKS - c - BLANK_HALF_TICKS;
    uintptr_t tail = (uintptr_t)edges + blank.tail * sizeof(blank_edge_t);

    if (__builtin_expect(!blank.started, 0)) {
        unsigned first = edge_time(crest + start);
        GTIM9->CCDAT4 = first;
        GTIM9->CCDAT5 = first;
    } else if (start - blank.last_end < BLANK_GAP_TICKS) {
        /* The preceding fall is still queued until at least tick 5200. */
        tail = (tail + EDGE_BYTES - sizeof(blank_edge_t)) & ~(uintptr_t)EDGE_BYTES;
    } else {
        tail = queue_edge(tail, edge_time(crest + start));
    }

    /* A narrow spread merges adjacent windows on each side of the valley. */
    if (c - a >= 2 * BLANK_HALF_TICKS + BLANK_GAP_TICKS) {
        tail = queue_gap(tail, mid - c, mid - b);
        tail = queue_gap(tail, mid - b, mid - a);
        tail = queue_gap(tail, mid - a, mid + a);
        tail = queue_gap(tail, mid + a, mid + b);
        tail = queue_gap(tail, mid + b, mid + c);
    } else {
        tail = queue_gap(tail, mid - a, mid + a);
    }
    blank.last_end = -start;
    tail = queue_edge(tail, edge_time(mid + c + BLANK_HALF_TICKS));
    blank.tail = (tail & (EDGE_BYTES - 1u)) / sizeof(blank_edge_t);
}

static inline void start_blanking(void)
{
    /* Arm both requests together after the first targets are in place. */
    DMA1_CH6->MADDR = (uint32_t)edges;
    DMA_SetCurrDataCounter(DMA1_CH6, 2 * BLANK_EDGE_COUNT);
    GTIM9->STS = ~(uint32_t)(TIM_FLAG_CC1 | TIM_FLAG_CC4);
    DMA1_CH6->CHCFG |= DMA_CHCFG1_CHEN;
    GTIM9->CCMOD3 = OC5_TOGGLE;
    GTIM9->DINTEN |= TIM_DMA_CC4 | TIM_INT_CC1;
    blank.started = true;
}

static void set_pwm(const axis_pwm_duty_t *duty)
{
    const int top = PWM_HALF_PERIOD_TICKS;
    pwm.a = (int)(duty->duty_a * top + 0.5f);
    pwm.b = (int)(duty->duty_b * top + 0.5f);
    pwm.c = (int)(duty->duty_c * top + 0.5f);
    ATIM1->CCDAT3 = pwm.a;
    ATIM1->CCDAT2 = pwm.b;
    ATIM1->CCDAT1 = pwm.c;
    pwm.pending = true;
}

void platform_blanking_update(void)
{
    /* 没有新提交时不续期。正常关桥已撤销截止事件，运行中漏交则由 CH1 刹车。 */
    if (!pwm.pending) return;
    pwm.pending = false;
    if ((ATIM1->STS & TIM_FLAG_BREAK) || (DMA1->INTSTS & DMA_INT_ERR6) ||
        (blank.started && (GTIM9->STS & TIM_FLAG_CC1))) {
        pwm_abort(AXIS_FAULT_PWM_DEADLINE);
        return;
    }

    const unsigned next = GTIM9->CNT < PWM_TICKS ? PWM_TICKS : 0u;
    prepare_blanking(next, pwm.a, pwm.b, pwm.c);
    __DMB();
    GTIM9->CCDAT1 = next + PWM_DEADLINE_TICKS;
    if (!blank.started) start_blanking();
}

static void read_current(axis_phase_current_t *current)
{
    /* Positive phase current lowers the differential ADC code. */
    const float amps_per_code = 1.0f / CURRENT_CODES_PER_A;
    current->ia = (2048.0f - analog_adc1[0]) * amps_per_code;
    current->ib = (2048.0f - analog_adc2[0]) * amps_per_code;
    current->ic = (2048.0f - analog_adc3[0]) * amps_per_code;
}

static float read_vbus(void)
{
    return analog_adc1[1] * (VBUS_DIVIDER_RATIO * ADC_VREF_V / 4096.0f);
}

/* Celsius at ADC codes 16, 32, ..., 4080. Generated from the NTC Beta equation. */

/* Driver NCP18XV103J03RB, 10 kOhm pull-up. */
static const float drv_ntc_c[] = {
    244.132505f, 200.353416f, 177.931543f, 163.212202f, 152.398209f, 143.919359f, 136.982530f, 131.134299f,
    126.092449f, 121.670056f, 117.737269f, 114.200425f, 110.989869f, 108.052468f, 105.346824f, 102.840087f,
    100.505777f, 98.322257f, 96.271629f, 94.338930f, 92.511531f, 90.778680f, 89.131150f, 87.560971f,
    86.061209f, 84.625802f, 83.249413f, 81.927329f, 80.655361f, 79.429775f, 78.247226f, 77.104709f,
    75.999511f, 74.929180f, 73.891488f, 72.884408f, 71.906090f, 70.954838f, 70.029101f, 69.127448f,
    68.248564f, 67.391232f, 66.554327f, 65.736806f, 64.937700f, 64.156109f, 63.391191f, 62.642164f,
    61.908294f, 61.188895f, 60.483325f, 59.790980f, 59.111293f, 58.443729f, 57.787786f, 57.142989f,
    56.508889f, 55.885065f, 55.271113f, 54.666655f, 54.071331f, 53.484798f, 52.906733f, 52.336825f,
    51.774782f, 51.220322f, 50.673181f, 50.133102f, 49.599842f, 49.073170f, 48.552863f, 48.038709f,
    47.530504f, 47.028052f, 46.531167f, 46.039669f, 45.553385f, 45.072150f, 44.595805f, 44.124195f,
    43.657174f, 43.194600f, 42.736334f, 42.282246f, 41.832206f, 41.386093f, 40.943787f, 40.505173f,
    40.070139f, 39.638578f, 39.210386f, 38.785461f, 38.363705f, 37.945024f, 37.529324f, 37.116517f,
    36.706515f, 36.299234f, 35.894591f, 35.492506f, 35.092901f, 34.695701f, 34.300831f, 33.908218f,
    33.517793f, 33.129486f, 32.743230f, 32.358960f, 31.976611f, 31.596120f, 31.217425f, 30.840467f,
    30.465186f, 30.091524f, 29.719424f, 29.348830f, 28.979687f, 28.611941f, 28.245539f, 27.880428f,
    27.516558f, 27.153877f, 26.792334f, 26.431882f, 26.072470f, 25.714051f, 25.356577f, 25.000000f,
    24.644274f, 24.289353f, 23.935190f, 23.581741f, 23.228959f, 22.876800f, 22.525219f, 22.174172f,
    21.823615f, 21.473503f, 21.123792f, 20.774439f, 20.425399f, 20.076629f, 19.728086f, 19.379724f,
    19.031501f, 18.683372f, 18.335293f, 17.987220f, 17.639108f, 17.290913f, 16.942589f, 16.594091f,
    16.245373f, 15.896390f, 15.547094f, 15.197438f, 14.847376f, 14.496859f, 14.145837f, 13.794263f,
    13.442085f, 13.089254f, 12.735717f, 12.381421f, 12.026314f, 11.670342f, 11.313448f, 10.955577f,
    10.596670f, 10.236669f, 9.875514f, 9.513144f, 9.149494f, 8.784501f, 8.418099f, 8.050220f,
    7.680793f, 7.309748f, 6.937010f, 6.562504f, 6.186151f, 5.807871f, 5.427581f, 5.045195f,
    4.660623f, 4.273775f, 3.884555f, 3.492865f, 3.098602f, 2.701661f, 2.301930f, 1.899297f,
    1.493641f, 1.084838f, 0.672759f, 0.257269f, -0.161773f, -0.584515f, -1.011112f, -1.441724f,
    -1.876522f, -2.315684f, -2.759397f, -3.207858f, -3.661274f, -4.119865f, -4.583861f, -5.053507f,
    -5.529061f, -6.010798f, -6.499009f, -6.994002f, -7.496109f, -8.005679f, -8.523088f, -9.048737f,
    -9.583057f, -10.126510f, -10.679592f, -11.242839f, -11.816830f, -12.402192f, -12.999604f, -13.609806f,
    -14.233605f, -14.871884f, -15.525611f, -16.195852f, -16.883786f, -17.590715f, -18.318093f, -19.067540f,
    -19.840879f, -20.640162f, -21.467716f, -22.326199f, -23.218655f, -24.148607f, -25.120157f, -26.138120f,
    -27.208210f, -28.337275f, -29.533626f, -30.807490f, -32.171658f, -33.642435f, -35.241078f, -36.996058f,
    -38.946808f, -41.150286f, -43.693412f, -46.719116f, -50.489324f, -55.574972f, -63.719479f,
};

/* Provisional motor NTC 100 kOhm B3950, 10 kOhm pull-up. */
static const float motor_ntc_c[] = {
    457.720220f, 374.221952f, 333.515398f, 307.506486f, 288.746467f, 274.238733f, 262.498632f, 252.689863f,
    244.298083f, 236.985990f, 230.521261f, 224.737555f, 219.511972f, 214.751318f, 210.383358f, 206.351050f,
    202.608616f, 199.118800f, 195.850901f, 192.779342f, 189.882605f, 187.142427f, 184.543184f, 182.071409f,
    179.715426f, 177.465041f, 175.311311f, 173.246348f, 171.263160f, 169.355526f, 167.517883f, 165.745244f,
    164.033116f, 162.377441f, 160.774542f, 159.221077f, 157.713999f, 156.250525f, 154.828105f, 153.444397f,
    152.097247f, 150.784668f, 149.504822f, 148.256009f, 147.036653f, 145.845286f, 144.680546f, 143.541160f,
    142.425941f, 141.333777f, 140.263630f, 139.214524f, 138.185543f, 137.175827f, 136.184565f, 135.210994f,
    134.254394f, 133.314084f, 132.389420f, 131.479796f, 130.584632f, 129.703383f, 128.835529f, 127.980577f,
    127.138059f, 126.307527f, 125.488556f, 124.680742f, 123.883697f, 123.097053f, 122.320457f, 121.553570f,
    120.796072f, 120.047652f, 119.308014f, 118.576875f, 117.853961f, 117.139013f, 116.431777f, 115.732012f,
    115.039487f, 114.353977f, 113.675267f, 113.003148f, 112.337422f, 111.677895f, 111.024380f, 110.376697f,
    109.734672f, 109.098137f, 108.466929f, 107.840890f, 107.219867f, 106.603714f, 105.992285f, 105.385442f,
    104.783050f, 104.184977f, 103.591097f, 103.001285f, 102.415420f, 101.833386f, 101.255067f, 100.680353f,
    100.109136f, 99.541309f, 98.976769f, 98.415415f, 97.857149f, 97.301874f, 96.749497f, 96.199926f,
    95.653069f, 95.108840f, 94.567150f, 94.027916f, 93.491054f, 92.956482f, 92.424120f, 91.893889f,
    91.365712f, 90.839511f, 90.315211f, 89.792739f, 89.272021f, 88.752985f, 88.235559f, 87.719674f,
    87.205260f, 86.692248f, 86.180569f, 85.670157f, 85.160944f, 84.652865f, 84.145853f, 83.639843f,
    83.134770f, 82.630569f, 82.127176f, 81.624527f, 81.122558f, 80.621205f, 80.120405f, 79.620095f,
    79.120210f, 78.620686f, 78.121462f, 77.622472f, 77.123652f, 76.624939f, 76.126268f, 75.627574f,
    75.128792f, 74.629856f, 74.130700f, 73.631258f, 73.131461f, 72.631243f, 72.130534f, 71.629265f,
    71.127365f, 70.624763f, 70.121387f, 69.617163f, 69.112017f, 68.605872f, 68.098653f, 67.590280f,
    67.080673f, 66.569750f, 66.057429f, 65.543624f, 65.028249f, 64.511213f, 63.992427f, 63.471796f,
    62.949226f, 62.424616f, 61.897868f, 61.368876f, 60.837533f, 60.303731f, 59.767354f, 59.228287f,
    58.686407f, 58.141591f, 57.593710f, 57.042628f, 56.488208f, 55.930306f, 55.368773f, 54.803454f,
    54.234188f, 53.660807f, 53.083137f, 52.500995f, 51.914191f, 51.322527f, 50.725794f, 50.123776f,
    49.516245f, 48.902960f, 48.283672f, 47.658115f, 47.026013f, 46.387071f, 45.740981f, 45.087415f,
    44.426029f, 43.756455f, 43.078305f, 42.391166f, 41.694599f, 40.988135f, 40.271275f, 39.543485f,
    38.804190f, 38.052779f, 37.288589f, 36.510908f, 35.718970f, 34.911942f, 34.088922f, 33.248929f,
    32.390895f, 31.513650f, 30.615913f, 29.696273f, 28.753176f, 27.784896f, 26.789518f, 25.764900f,
    24.708644f, 23.618042f, 22.490030f, 21.321114f, 20.107288f, 18.843924f, 17.525640f, 16.146116f,
    14.697867f, 13.171926f, 11.557422f, 9.840993f, 8.005944f, 6.031020f, 3.888549f, 1.541516f,
    -1.061260f, -3.993580f, -7.367836f, -11.368413f, -16.332253f, -22.991148f, -33.567929f,
};

static inline float ntc_temp_c(uint16_t raw, const float *table)
{
    if (raw < 16u || raw > 4079u) {
        return NAN;
    }

    const unsigned index = (raw >> 4) - 1u;
    const float fraction = (float)(raw & 15u) * (1.0f / 16.0f);
    const float base = table[index];
    return base + fraction * (table[index + 1u] - base);
}

static float read_motor_temp(void)
{
    return ntc_temp_c(analog_adc2[1], motor_ntc_c);
}

static float read_driver_temp(void)
{
    return ntc_temp_c(analog_adc1[2], drv_ntc_c);
}

static bool read_pwm_state(void)
{
    return (ATIM1->BKDT & TIM_BKDT_MOEN) != 0u;
}

static void set_pwm_state(bool enable)
{
    if (!enable) {
        TIM_EnableCtrlPwmOutputs(ATIM1, DISABLE);
        stop_blanking();
        if (read_pwm_state()) pwm_abort(AXIS_FAULT_PWM_STATE);
        return;
    }

    /* 首次开桥对齐 50% 中性拍的消隐窗口，等候有界。禁止清除已锁存的 BREAK。 */
    if (!blank.started || !(ATIM1->BKDT & TIM_BKDT_BKEN) ||
        (ATIM1->STS & TIM_FLAG_BREAK) || (DMA1->INTSTS & DMA_INT_ERR6)) return;
    const unsigned base = GTIM9->CNT < PWM_TICKS ? 0u : PWM_TICKS;
    unsigned timeout = 512u;
    while (GTIM9->CNT < base + PWM_ENABLE_TICK && --timeout) {}
    if (!timeout || GTIM9->CNT - base >= NEUTRAL_BLANK_END - 100u ||
        GTIM9->CCDAT5 != base + NEUTRAL_BLANK_END || GTIM9->CCDAT4 != GTIM9->CCDAT5 ||
        (GTIM9->STS & TIM_FLAG_CC1) || (ATIM1->STS & TIM_FLAG_BREAK) ||
        (DMA1->INTSTS & DMA_INT_ERR6)) {
        pwm_abort(AXIS_FAULT_PWM_WINDOW);
        return;
    }
    TIM_EnableCtrlPwmOutputs(ATIM1, ENABLE);
    __DSB();
}

const axis_ops_t axis_ops = {
    .read_enc = read_enc,
    .read_current = read_current,
    .read_vbus = read_vbus,
    .read_motor_temp = read_motor_temp,
    .read_driver_temp = read_driver_temp,
    .set_pwm_state = set_pwm_state,
    .read_pwm_state = read_pwm_state,
    .set_pwm = set_pwm,
    .read_pwm_trip = read_pwm_trip,
};

static void init_adc(ADC_Module *adc, const uint8_t *slots, unsigned count)
{
    ADC_InitType cfg;
    ADC_InitStruct(&cfg);
    cfg.WorkMode = ADC_WORKMODE_INDEPENDENT;
    cfg.MultiChEn = count > 1 ? ENABLE : DISABLE;
    cfg.ContinueConvEn = DISABLE;
    cfg.ExtTrigSelect = ADC_EXT_TRIG_REG_CONV_ATIM1_TRGO2;
    cfg.DatAlign = ADC_DAT_ALIGN_R;
    cfg.ChsNumber = count;
    cfg.Resolution = ADC_DATA_RES_12BIT;
    ADC_Init(adc, &cfg);
    ADC_SelectClockMode(adc, ADC_CLOCK_MODE_AHB);
    ADC_EnableCH1PositiveEndConnetPGA_P(adc, ENABLE);
    ADC_EnableCH1NegtiveEndConnetPGA_N(adc, ENABLE);
    ADC_SetChannelSingleDiff(adc, ADC_CH_1, ADC_DIFFERENTIAL_ENDED);
    unsigned slot = 0;
    while (slot < count) {
        ADC_ConfigRegularChannel(adc, slots[slot], slot + 1, ADC_SAMP_TIME_CYCLES_7_5);
        ++slot;
    }
    ADC_SetDMATransferMode(adc, ADC_MULTI_REG_DMA_EACH_ADC);
    ADC_Enable(adc, ENABLE);
    while (!ADC_GetFlagStatus(adc, ADC_FLAG_RDY)) {}
    ADC_CalibrationOperation(adc, ADC_CALIBRATION_SINGLE_MODE);
    while (ADC_GetCalibrationStatus(adc, ADC_CALIBRATION_SINGLE_MODE)) {}
    ADC_CalibrationOperation(adc, ADC_CALIBRATION_DIFF_MODE);
    while (ADC_GetCalibrationStatus(adc, ADC_CALIBRATION_DIFF_MODE)) {}
    ADC_SetRegularTriggerEdge(adc, ADC_REG_TRIG_EXT_RISING);
}

static void init_dma(DMA_ChannelType *channel, uint32_t request, ADC_Module *adc,
                     volatile uint16_t *samples, unsigned count)
{
    DMA_InitType cfg;
    DMA_StructInit(&cfg);
    cfg.PeriphAddr = (uint32_t)&adc->DAT;
    cfg.MemAddr = (uint32_t)samples;
    cfg.BufSize = count;
    cfg.Direction = DMA_DIR_PERIPH_SRC;
    cfg.MemoryInc = DMA_MEM_INC_ENABLE;
    cfg.MemDataSize = DMA_MEM_DATA_WIDTH_HALFWORD;
    cfg.PeriphDataSize = DMA_PERIPH_DATA_WIDTH_HALFWORD;
    cfg.CircularMode = DMA_MODE_CIRCULAR;
    cfg.Priority = DMA_PRIORITY_VERY_HIGH;
    DMA_Init(channel, &cfg);
    DMA_RequestRemap(request, channel, ENABLE);
}

void Peripherals_Init(void)
{
    static const uint8_t slots1[] = {ADC_CH_1, ADC_CH_3, ADC_CH_12};
    static const uint8_t slots2[] = {ADC_CH_1, ADC_CH_12};
    static const uint8_t slots3[] = {ADC_CH_1};
    NVIC_SetPriorityGrouping(0u);
    RCC_EnableHsi(ENABLE);
    while (RCC_GetFlagStatus(RCC_FLAG_HSIRDF) == RESET) {}
    RCC_ConfigAdc1mClk(RCC_ADC1MCLK_SRC_HSI, RCC_ADC1MCLK_DIV8);
    RCC_ConfigAdcHclk(RCC_ADCHCLK_DIV3);
    RCC_ConfigATimClk(RCC_ATIM_CLKSRC_HCLK);
    RCC_ConfigGTimClk(RCC_GTIM_CLKSRC_SYSCLK);
    RCC_ConfigFDCANPllClk(RCC_FDCAN_PLLSRC_DIV5);
    RCC_ConfigFDCANClksrc(RCC_FDCAN_CLKSRC_PLL);
    RCC_EnableAHB1PeriphClk(RCC_AHB_PERIPHEN_GPIOA | RCC_AHB_PERIPHEN_GPIOB | RCC_AHB_PERIPHEN_GPIOC |
                            RCC_AHB_PERIPHEN_DAC56 | RCC_AHB_PERIPHEN_DAC78 |
                            RCC_AHB_PERIPHEN_ADC1 | RCC_AHB_PERIPHEN_ADC2 | RCC_AHB_PERIPHEN_ADC3, ENABLE);
    RCC_EnableAHBPeriphClk(RCC_AHB_PERIPHEN_ATIM1 | RCC_AHB_PERIPHEN_DMA1 |
                            RCC_AHB_PERIPHEN_DMA2, ENABLE);
    RCC_EnableAPB1PeriphClk(RCC_APB1_PERIPH_DAC12 | RCC_APB1_PERIPH_DAC34 |
                            RCC_APB1_PERIPH_SPI3 | RCC_APB1_PERIPH_FDCAN1 |
                            RCC_APB1_PERIPH_GTIM1 | RCC_APB1_PERIPH_GTIM2, ENABLE);
    RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_PGA | RCC_APB2_PERIPH_AFIO | RCC_APB2_PERIPH_SPI1 |
                            RCC_APB2_PERIPH_COMP | RCC_APB2_PERIPH_COMPFILT | RCC_APB2_PERIPH_GTIM9, ENABLE);
    init_timers();
    init_pins();
    init_encoder_spi();
    init_encoder_sampling();
    init_fdcan();
    init_debug_dacs();
    init_pga(PGA1, PGA1_CTRL_VPSEL_PA3, PGA1_CTRL_VMSEL_PA2);
    init_pga(PGA2, PGA2_CTRL_VPSEL_PA4, PGA2_CTRL_VMSEL_PA5);
    init_pga(PGA3, PGA3_CTRL_VPSEL_PB0, PGA3_CTRL_VMSEL_PC4);
    init_overcurrent();
    init_adc(ADC1, slots1, sizeof slots1);
    init_adc(ADC2, slots2, sizeof slots2);
    init_adc(ADC3, slots3, sizeof slots3);
    init_dma(DMA1_CH1, DMA_REMAP_ADC1, ADC1, analog_adc1, sizeof slots1);
    init_dma(DMA1_CH2, DMA_REMAP_ADC2, ADC2, analog_adc2, sizeof slots2);
    init_dma(DMA1_CH3, DMA_REMAP_ADC3, ADC3, analog_adc3, sizeof slots3);
    DMA_ClearFlag(DMA_FLAG_TC1, DMA1);
    DMA_ConfigInt(DMA1_CH1, DMA_INT_TXC, ENABLE);
    DMA_EnableChannel(DMA1_CH1, ENABLE);
    DMA_EnableChannel(DMA1_CH2, ENABLE);
    DMA_EnableChannel(DMA1_CH3, ENABLE);
    NVIC_SetPriority(DMA1_Channel1_IRQn, IRQ_PRIORITY_ADC_DMA);
    NVIC_EnableIRQ(DMA1_Channel1_IRQn);

    /* Arm both reset-mode encoder timers before ATIM1 emits the first PWM crest trigger. */
    TIM_Enable(GTIM1, ENABLE);
    TIM_Enable(GTIM2, ENABLE);
    TIM_Enable(ATIM1, ENABLE);
}
