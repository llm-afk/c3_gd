#include "gd32c10x.h"
#include "gd_board.h"
#include "kth.h"
#include "axis.h"
#include "gd_plan.h"
#include "gd_gate.h"
#include "gd_ntc.h"

// No software command may route PWM to unverified hardware.
enum { BOARD_COMMISSIONED = 0 };
#include "sys_led.h"
#include "encoder_input.h"
#include <math.h>
#include "FreeRTOS.h"
#include "task.h"
volatile uint32_t gd_diag[19];

#define CPU_HZ 120000000u
#define PERIOD (CPU_HZ / AXIS_FAST_HZ)
_Static_assert(CPU_HZ % AXIS_FAST_HZ == 0, "timer divider");
static volatile uint16_t scans[3];
static volatile uint16_t analog[6];
static kth_sample_t latest;
volatile uint32_t gd_peak_cycles, gd_overruns, gd_dma_errors, gd_reset_flags;
volatile uint32_t gd_stage;
static volatile axis_fault_t trip = AXIS_FAULT_NONE;

static void led_on(void) { GPIO_BOP(GPIOB) = GPIO_PIN_12; }
static void led_off(void) { GPIO_BC(GPIOB) = GPIO_PIN_12; }
const sys_led_ops_t sys_led_ops = { .on = led_on, .off = led_off };

static void pins_off(void)
{
    const unsigned pa = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10;
    const unsigned pb = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
    GPIO_BC(GPIOA) = pa;
    GPIO_BC(GPIOB) = pb;
    gpio_init(GPIOA, GPIO_MODE_OUT_PP, GPIO_OSPEED_2MHZ, pa);
    gpio_init(GPIOB, GPIO_MODE_OUT_PP, GPIO_OSPEED_2MHZ, pb);
}

void Platform_RtosFail(void)
{
    __disable_irq();
    pins_off();
    gd_stage = 0xff;
    for (;;) __WFI();
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task;
    (void)name;
    Platform_RtosFail();
}

static bool board_read(unsigned i, uint16_t *angle)
{
    if (!(latest.valid & (1u << i))) return false;
    *angle = latest.channel[i].raw;
    return true;
}
static bool board_read_offaxis_a(uint16_t *raw) { return board_read(KTH_A,raw); }
static bool board_read_offaxis_b(uint16_t *raw) { return board_read(KTH_B,raw); }
static bool board_read_secondary(uint16_t *raw) { return board_read(KTH_C,raw); }
static bool board_fuse_primary(uint16_t a, uint16_t b, uint16_t *primary)
{
    // Mounting, magnet pole count and phase relation are not yet known.
    (void)a; (void)b; (void)primary;
    return false;
}
static void read_enc(axis_encoder_fb_t *fb) { encoder_input_read(fb); }
static void currents(axis_phase_current_t *out)
{
    const float scale = 1.f/GD_CODES_PER_A;
    out->ia = (2048.f - analog[0]) * scale;
    out->ib = (2048.f - analog[1]) * scale;
    out->ic = (2048.f - analog[2]) * scale;
}
static float bus(void) { return analog[3] * (3.3f * 31.f / 4095.f); }
static float motor(void) { return NAN; }
static float driver(void)
{
    return gd_driver_temp(analog[5]);
}
// Keep POEN clear and the six gate inputs in GPIO-low mode during commissioning.
static bool pwm_state(void) { return (TIMER_CCHP(TIMER0) & TIMER_CCHP_POEN) != 0; }
static void shut_down(axis_fault_t fault)
{
    TIMER_CCHP(TIMER0) &= ~TIMER_CCHP_POEN;
    if (trip == AXIS_FAULT_NONE || fault == AXIS_FAULT_BREAK) trip = fault;
}
static void pwm_enable(bool enable)
{
    if (!enable) {
        gd_gate_off();
        return;
    }
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    bool ready = BOARD_COMMISSIONED && gd_stage==3 && trip==AXIS_FAULT_NONE;
    if (!gd_gate_arm(ready)) shut_down(AXIS_FAULT_CONFIG);
    __set_PRIMASK(mask);
}
static axis_fault_t reason(void)
{
    return (TIMER_INTF(TIMER0) & TIMER_INTF_BRKIF) ? AXIS_FAULT_BREAK : trip;
}
static axis_pwm_duty_t previous;
static gd_plan_t current_plan;
static void preload(gd_plan_t p)
{
    // M1/M2/M3 are wired to CH2/CH1/CH0 respectively.
    TIMER_CH2CV(TIMER0) = p.cmp[0];
    TIMER_CH1CV(TIMER0) = p.cmp[1];
    TIMER_CH0CV(TIMER0) = p.cmp[2];
    ADC_ISQ(ADC0) = gd_sequence(p.first,p.third);
    ADC_ISQ(ADC1) = gd_sequence(p.second,p.first);
    current_plan = p;
}
static void pwm_write(const axis_pwm_duty_t *d)
{
    gd_plan_t plan;
    if (!gd_plan(previous,*d,&plan)) {
        shut_down(AXIS_FAULT_PWM_WINDOW);
        return;
    }
    if (!(TIMER_CTL0(TIMER0) & TIMER_CTL0_DIR) && TIMER_CNT(TIMER0) >= GD_TOP-GD_COMMIT) {
        shut_down(AXIS_FAULT_PWM_DEADLINE);
        return;
    }
    preload(plan);
    previous = *d;
}
const axis_ops_t axis_ops = {
    .read_enc=read_enc, .read_current=currents, .read_vbus=bus, .read_motor_temp=motor,
    .read_driver_temp=driver, .read_pwm_state=pwm_state, .set_pwm_state=pwm_enable,
    .set_pwm=pwm_write, .read_pwm_trip=reason
};

static bool wait_adc(uint32_t adc, unsigned bit)
{
    uint32_t start = kth_cycles();
    ADC_CTL1(adc) |= bit;
    while (ADC_CTL1(adc) & bit)
        if (kth_cycles() - start > CPU_HZ/100) return false;
    return true;
}

static void init_pwm(void)
{
    rcu_periph_clock_enable(RCU_TIMER0);
    timer_deinit(TIMER0);
    // TIMER0 is in reset state: PSC=0, CREP=0, active-high outputs, idle low.
    TIMER_CTL0(TIMER0) = TIMER_COUNTER_CENTER_UP;
    TIMER_CAR(TIMER0) = GD_TOP;
    TIMER_CCHP(TIMER0) = TIMER_CCHP_IOS | TIMER_CCHP_ROS | GD_DEAD;
    const unsigned pwm = TIMER_OC_MODE_PWM0 | TIMER_OC_SHADOW_ENABLE;
    TIMER_CHCTL0(TIMER0) = pwm | (pwm<<8);
    TIMER_CHCTL1(TIMER0) = pwm | (TIMER_OC_MODE_PWM1<<8);
    TIMER_CHCTL2(TIMER0) = TIMER_CHCTL2_CH0EN | TIMER_CHCTL2_CH0NEN |
                           TIMER_CHCTL2_CH1EN | TIMER_CHCTL2_CH1NEN |
                           TIMER_CHCTL2_CH2EN | TIMER_CHCTL2_CH2NEN;
    TIMER_CH3CV(TIMER0) = GD_TOP-GD_ADVANCE;
    timer_master_output_trigger_source_select(TIMER0,TIMER_TRI_OUT_SRC_O3CPRE);
    previous = (axis_pwm_duty_t){.duty_a=.5f,.duty_b=.5f,.duty_c=.5f};
    gd_plan_t neutral;
    gd_plan(previous,previous,&neutral);
    preload(neutral);
    // First update at crest, then every other extremum.
    TIMER_SWEVG(TIMER0) = TIMER_SWEVG_UPG;
    TIMER_CREP(TIMER0) = 1;
    TIMER_INTF(TIMER0) = 0;
    if (BOARD_COMMISSIONED) {
        gpio_init(GPIOA,GPIO_MODE_AF_PP,GPIO_OSPEED_50MHZ,GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10);
        gpio_init(GPIOB,GPIO_MODE_AF_PP,GPIO_OSPEED_50MHZ,GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15);
    }
}

static bool init_scan(void)
{
    _Static_assert(PERIOD == 2*GD_TOP, "center aligned timer period");
    rcu_periph_clock_enable(RCU_ADC0);
    rcu_periph_clock_enable(RCU_ADC1);
    rcu_periph_clock_enable(RCU_DMA0);
    rcu_adc_clock_config(RCU_CKADC_CKAPB2_DIV4);
    gpio_init(GPIOA, GPIO_MODE_AIN, GPIO_OSPEED_MAX, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3);
    gpio_init(GPIOB, GPIO_MODE_AIN, GPIO_OSPEED_MAX, GPIO_PIN_0|GPIO_PIN_1);
    adc_deinit(ADC0);
    adc_deinit(ADC1);
    adc_mode_config(ADC_DAUL_INSERTED_PARALLEL);
    uint16_t low, high;
    if (!gd_window(axis_cfg.hw_overcurrent_a,&low,&high) ||
        !(axis_cfg.hw_overcurrent_a>axis_current_cfg.current_limit_a)) return false;
    const uint32_t units[]={ADC0,ADC1};
    for (unsigned i=0;i<2;i++) {
        uint32_t adc=units[i];
        adc_special_function_config(adc, ADC_SCAN_MODE, ENABLE);
        adc_resolution_config(adc, ADC_RESOLUTION_12B);
        adc_data_alignment_config(adc, ADC_DATAALIGN_RIGHT);
        adc_channel_length_config(adc,ADC_INSERTED_CHANNEL,2);
        for (unsigned ch=0;ch<3;ch++)
            adc_inserted_channel_config(adc,0,ch,ADC_SAMPLETIME_13POINT5);
        adc_external_trigger_source_config(adc,ADC_INSERTED_CHANNEL,
            i ? ADC0_1_EXTTRIG_INSERTED_NONE : ADC0_1_EXTTRIG_INSERTED_T0_TRGO);
        adc_watchdog_threshold_config(adc,low,high);
        adc_watchdog_group_channel_enable(adc,ADC_INSERTED_CHANNEL);
        adc_enable(adc);
        for (unsigned j=0;j<12000;j++) __NOP();
        if (!wait_adc(adc,ADC_CTL1_RSTCLB) || !wait_adc(adc,ADC_CTL1_CLB)) return false;
    }
    adc_channel_length_config(ADC0,ADC_REGULAR_CHANNEL,3);
    const uint8_t aux[]={3,8,9};
    for (unsigned i=0;i<3;i++)
        adc_regular_channel_config(ADC0,i,aux[i],ADC_SAMPLETIME_55POINT5);
    adc_external_trigger_source_config(ADC0,ADC_REGULAR_CHANNEL,ADC0_1_EXTTRIG_REGULAR_NONE);
    adc_external_trigger_config(ADC0,ADC_REGULAR_CHANNEL,ENABLE);
    dma_parameter_struct dma = {
        .periph_addr=(uint32_t)&ADC_RDATA(ADC0), .memory_addr=(uint32_t)scans,
        .memory_inc=DMA_MEMORY_INCREASE_ENABLE, .periph_inc=DMA_PERIPH_INCREASE_DISABLE,
        .periph_width=DMA_PERIPHERAL_WIDTH_16BIT, .memory_width=DMA_MEMORY_WIDTH_16BIT,
        .direction=DMA_PERIPHERAL_TO_MEMORY, .number=3, .priority=DMA_PRIORITY_HIGH
    };
    dma_deinit(DMA0, DMA_CH0);
    dma_init(DMA0,DMA_CH0,&dma);
    dma_circulation_enable(DMA0,DMA_CH0);
    dma_channel_enable(DMA0,DMA_CH0);
    adc_dma_mode_enable(ADC0);
    init_pwm();
    NVIC_SetPriority(ADC0_1_IRQn,0);
    NVIC_SetPriority(TIMER0_Channel_IRQn,1);
    NVIC_EnableIRQ(TIMER0_Channel_IRQn);
    NVIC_EnableIRQ(ADC0_1_IRQn);
    ADC_STAT(ADC0)=0;
    ADC_STAT(ADC1)=0;
    ADC_CTL0(ADC1) |= ADC_CTL0_WDEIE;
    ADC_CTL0(ADC0) |= ADC_CTL0_WDEIE | ADC_CTL0_EOICIE;
    const unsigned mask = ADC_CTL0_RWDEN|ADC_CTL0_IWDEN|ADC_CTL0_WDSC|ADC_CTL0_WDEIE;
    for (unsigned i=0;i<2;i++) {
        uint32_t adc=units[i];
        if ((ADC_CTL0(adc)&mask)!=(ADC_CTL0_IWDEN|ADC_CTL0_WDEIE) ||
            ADC_WDLT(adc)!=low || ADC_WDHT(adc)!=high) return false;
    }
    if (pwm_state() || (TIMER_CCHP(TIMER0)&TIMER_CCHP_OAEN)) return false;
    adc_external_trigger_config(ADC1,ADC_INSERTED_CHANNEL,ENABLE);
    adc_external_trigger_config(ADC0,ADC_INSERTED_CHANNEL,ENABLE);
    adc_software_trigger_enable(ADC0,ADC_REGULAR_CHANNEL);
    timer_enable(TIMER0);
    return true;
}

static volatile bool busy;
static volatile uint32_t started;
static void stop_scan(axis_fault_t fault, unsigned stage)
{
    shut_down(fault);
    timer_disable(TIMER0);
    ADC_CTL0(ADC0) &= ~ADC_CTL0_EOICIE;
    gd_stage=stage;
    kth_dma_abort();
    gd_diag[1] &= ~7u;
}

// Slow-task backstop for a stopped trigger. No motor command can restart sampling.
void gd_check_sampling(void)
{
    static unsigned last, missed;
    if (gd_stage!=3 && gd_stage!=6) return;
    unsigned seq=gd_diag[0];
    missed = seq==last ? missed+1 : 0;
    last=seq;
    if (missed<2) return;
    uint32_t mask=__get_PRIMASK();
    __disable_irq();
    if (gd_diag[0]==seq && (gd_stage==3 || gd_stage==6)) {
        gd_diag[15]=++gd_overruns;
        stop_scan(AXIS_FAULT_PWM_DEADLINE,5);
    }
    __set_PRIMASK(mask);
}

// Watchdogs share this vector with inserted completion. No RTOS calls here.
void ADC0_1_IRQHandler(void)
{
    unsigned a=ADC_STAT(ADC0), b=ADC_STAT(ADC1);
    if (((a|b)&ADC_STAT_WDE) && trip!=AXIS_FAULT_BREAK) {
        gd_gate_break();
        trip = AXIS_FAULT_BREAK;
        ADC_CTL0(ADC0) &= ~ADC_CTL0_WDEIE;
        ADC_CTL0(ADC1) &= ~ADC_CTL0_WDEIE;
        ADC_STAT(ADC0) = ~ADC_STAT_WDE;
        ADC_STAT(ADC1) = ~ADC_STAT_WDE;
        gd_diag[18] |= (a&1u) | ((b&1u)<<1);
    }
    if (!(a&ADC_STAT_EOIC) || gd_stage==5 || gd_stage==7) return;
    ADC_STAT(ADC0) = ~ADC_STAT_EOIC;
    ADC_STAT(ADC1) = ~ADC_STAT_EOIC;
    if (busy || !(b&ADC_STAT_EOIC)) {
        gd_diag[15] = ++gd_overruns;
        stop_scan(AXIS_FAULT_PWM_DEADLINE,5);
        return;
    }
    busy=true;
    started=kth_cycles();
    analog[current_plan.first]=ADC_IDATA0(ADC0);
    analog[current_plan.second]=ADC_IDATA0(ADC1);
    analog[current_plan.third]=ADC_IDATA1(ADC0);
    // Dedicated deferred IRQ; TIMER0 CC interrupt sources stay masked.
    NVIC_SetPendingIRQ(TIMER0_Channel_IRQn);
}

void TIMER0_Channel_IRQHandler(void)
{
    if (!busy || gd_stage==5 || gd_stage==7) return;
    unsigned flags=DMA_INTF(DMA0);
    if ((flags & DMA_FLAG_ERR) || !(flags & DMA_FLAG_FTF)) {
        gd_diag[16]=++gd_dma_errors;
        stop_scan(AXIS_FAULT_PWM_DMA,7);
        return;
    }
    for (unsigned i=0;i<3;i++) analog[i+3]=scans[i];
    DMA_INTC(DMA0)=15u;
    adc_software_trigger_enable(ADC0,ADC_REGULAR_CHANNEL);
    kth_dma_start();
    if (gd_stage==5 || gd_stage==7) kth_dma_abort();
}

// Called by the last RX completion, same priority as TIMER0_Channel.
void gd_encoder_done(bool ok)
{
    if (!busy || gd_stage==5 || gd_stage==7) return;
    if (!ok) {
        gd_diag[16]=++gd_dma_errors;
        stop_scan(AXIS_FAULT_PWM_DMA,7);
        return;
    }
    kth_dma_publish(&latest);
    uint32_t status = latest.valid;
    for (unsigned i=0; i<KTH_COUNT; ++i) {
        const kth_channel_t *ch = &latest.channel[i];
        gd_diag[2+i] = ch->raw;
        gd_diag[5+i] = latest.sequence - ch->good;
        status |= (uint32_t)ch->config_status << (8*(i+1));
    }
    gd_diag[1] = status;
    for (unsigned i=0; i<6; ++i) gd_diag[8+i] = analog[i];
    axis_fast_loop();
    unsigned cycles = kth_cycles() - started;
    if (cycles >= PERIOD && gd_stage!=5) {
        gd_diag[15] = ++gd_overruns;
        stop_scan(AXIS_FAULT_PWM_DEADLINE,5);
    }
    if (cycles > gd_peak_cycles) gd_peak_cycles = cycles;
    gd_diag[14] = gd_peak_cycles;
    gd_diag[0] = latest.sequence;
    if (gd_stage==5) gd_diag[1] &= ~7u;
    busy=false;
}

void Peripherals_Init(void)
{
    gd_reset_flags = RCU_RSTSCK;
    rcu_periph_clock_enable(RCU_AF);
    rcu_periph_clock_enable(RCU_GPIOA);
    rcu_periph_clock_enable(RCU_GPIOB);
    pins_off();
    led_off();
    gpio_init(GPIOB, GPIO_MODE_OUT_PP, GPIO_OSPEED_2MHZ, GPIO_PIN_12);
    gd_stage = 1;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    uint32_t start = kth_cycles();
    for (unsigned i=0;i<100;i++) __NOP();
    if (start == kth_cycles() || SystemCoreClock != CPU_HZ) Platform_RtosFail();
    NVIC_SetPriorityGrouping(0);
    kth_bus_init();
    while (kth_cycles()-start < CPU_HZ/40u) {}
    for (unsigned i=0; i<KTH_COUNT; ++i) {
        kth_channel_t *ch = &latest.channel[i];
        static const uint8_t planes[] = {GD_KTH_A_AXIS, GD_KTH_B_AXIS, KTH_4Z};
        ch->config_status = kth_setup_axis(i,planes[i],&ch->axis);
        gd_diag[17] |= (uint32_t)ch->axis << (8*i);
    }
    kth_dma_init();
    gd_stage = 2;
    gd_stage = gd_can_init() ? 3 : 6;
    if (!init_scan()) {
        trip = AXIS_FAULT_CONFIG;
        gd_stage = 4;
    }
}
