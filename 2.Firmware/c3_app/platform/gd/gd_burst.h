#pragma once
#ifdef GD_SWEEP
#error No sweep support in isolated burst capture
#endif
// One cold-start capture before any SPI, CAN or PWM timer setup.
// Each DMA block is a different time interval. No channel multiplexing inside it.
#ifdef GD_VREF
enum { BURST_LEN=416, BURST_COUNT=10 };
#else
enum { BURST_LEN=768, BURST_COUNT=5 };
#endif
volatile struct {
    uint32_t done, elapsed[BURST_COUNT], cfg, status;
#ifdef GD_VREF
    uint32_t prescaler[BURST_COUNT], ctl[BURST_COUNT], seq[BURST_COUNT];
#endif
    uint16_t data[BURST_COUNT][BURST_LEN];
} gd_burst;
static bool burst_capture(void)
{
#ifdef GD_VREF
    // A and internal reference in separate blocks at each ADC clock.
    static const uint8_t channels[BURST_COUNT]={0,17,0,17,0,17,17,17,17,17};
    static const uint8_t clocks[BURST_COUNT]={1,1,2,2,3,3,1,2,1,2};
    static const uint8_t times[BURST_COUNT]={2,2,2,2,2,2,5,5,7,7};
    _Static_assert(RCU_CKADC_CKAPB2_DIV4==1 && RCU_CKADC_CKAPB2_DIV6==2 &&
                   RCU_CKADC_CKAPB2_DIV8==3, "ADC prescaler");
#else
    static const uint8_t channels[5]={0,1,2,3,8};
#endif
    rcu_periph_clock_enable(RCU_TIMER0);
    timer_deinit(TIMER0);
    pins_off();
    rcu_periph_clock_enable(RCU_ADC0);
    rcu_periph_clock_enable(RCU_DMA0);
    rcu_adc_clock_config(RCU_CKADC_CKAPB2_DIV4);
    gd_burst.cfg=RCU_CFG0;
    gpio_init(GPIOA,GPIO_MODE_AIN,GPIO_OSPEED_MAX,15);
    gpio_init(GPIOB,GPIO_MODE_AIN,GPIO_OSPEED_MAX,GPIO_PIN_8);
    uint32_t t=kth_cycles();
    while (kth_cycles()-t<CPU_HZ/5) {}
    for (unsigned j=0;j<BURST_COUNT;j++) {
        if (pwm_state() || TIMER_CHCTL2(TIMER0) || (GPIO_OCTL(GPIOA)&0x700u) ||
            (GPIO_OCTL(GPIOB)&0xe000u)) return false;
        adc_deinit(ADC0);
        dma_deinit(DMA0,DMA_CH0);
        adc_channel_length_config(ADC0,ADC_REGULAR_CHANNEL,1);
#ifdef GD_VREF
        rcu_adc_clock_config(clocks[j]);
        gd_burst.prescaler[j]=RCU_CFG0;
        adc_regular_channel_config(ADC0,0,channels[j],times[j]);
        ADC_CTL1(ADC0)|=ADC_CTL1_TSVREN;
#else
        adc_regular_channel_config(ADC0,0,channels[j],ADC_SAMPLETIME_13POINT5);
#endif
        adc_external_trigger_source_config(ADC0,ADC_REGULAR_CHANNEL,ADC0_1_EXTTRIG_REGULAR_NONE);
        adc_special_function_config(ADC0,ADC_CONTINUOUS_MODE,ENABLE);
        adc_enable(ADC0);
        for (unsigned k=0;k<12000;k++) __NOP();
        if (!wait_adc(ADC0,ADC_CTL1_RSTCLB) || !wait_adc(ADC0,ADC_CTL1_CLB)) return false;
        dma_parameter_struct d={
            .periph_addr=(uint32_t)&ADC_RDATA(ADC0),.memory_addr=(uint32_t)gd_burst.data[j],
            .memory_inc=DMA_MEMORY_INCREASE_ENABLE,.periph_inc=DMA_PERIPH_INCREASE_DISABLE,
            .periph_width=DMA_PERIPHERAL_WIDTH_16BIT,.memory_width=DMA_MEMORY_WIDTH_16BIT,
            .direction=DMA_PERIPHERAL_TO_MEMORY,.number=BURST_LEN,.priority=DMA_PRIORITY_HIGH
        };
        dma_init(DMA0,DMA_CH0,&d);
        DMA_INTC(DMA0)=15u;
        dma_channel_enable(DMA0,DMA_CH0);
        adc_dma_mode_enable(ADC0);
        adc_external_trigger_config(ADC0,ADC_REGULAR_CHANNEL,ENABLE);
#ifdef GD_VREF
        gd_burst.ctl[j]=ADC_CTL1(ADC0);
        gd_burst.seq[j]=ADC_RSQ2(ADC0);
        if ((gd_burst.seq[j]&31u)!=channels[j] || !(gd_burst.ctl[j]&ADC_CTL1_TSVREN)) return false;
        t=kth_cycles();
        while (kth_cycles()-t<CPU_HZ/1000u) {}
#endif
        t=kth_cycles();
        adc_software_trigger_enable(ADC0,ADC_REGULAR_CHANNEL);
        while (!(DMA_INTF(DMA0)&(DMA_FLAG_FTF|DMA_FLAG_ERR)) && kth_cycles()-t<CPU_HZ/100) {}
        gd_burst.elapsed[j]=kth_cycles()-t;
        gd_burst.status=DMA_INTF(DMA0)&15;
        adc_disable(ADC0);
        dma_channel_disable(DMA0,DMA_CH0);
        if ((gd_burst.status&(DMA_FLAG_FTF|DMA_FLAG_ERR))!=DMA_FLAG_FTF || DMA_CHCNT(DMA0,0)) return false;
        gd_burst.done=j+1;
    }
    dma_deinit(DMA0,DMA_CH0);
    adc_deinit(ADC0);
    rcu_adc_clock_config(RCU_CKADC_CKAPB2_DIV4);
    return true;
}
