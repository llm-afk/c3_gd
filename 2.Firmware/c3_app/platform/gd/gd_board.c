#include "gd32c10x.h"
#include "gd_board.h"
#include "kth.h"
#include "kth_window.h"
volatile kth_window_t gd_kth_window;
#include "axis.h"
#include "gd_plan.h"
#ifdef GD_CONSOLE
#include "gd_console_ident.h"
extern bool gd_axis_permit(void);
#endif
#include "gd_gate.h"
#include "gd_ntc.h"

// No software command may route PWM to unverified hardware.
enum { BOARD_COMMISSIONED = 0 };
#ifdef GD_SWEEP
#include "gd_sweep.h"
#endif
#include "sys_led.h"
#include "encoder_input.h"
#ifdef C3_RTT_OBS
#include "axis_rtt_obs.h"
#endif
#include <math.h>
#include "FreeRTOS.h"
#include "task.h"
volatile uint32_t gd_diag[19];
#ifdef GD_PLANE_TEST
volatile uint32_t gd_planes[3];
#endif
#ifndef GD_KTH_C_AXIS
#define GD_KTH_C_AXIS KTH_4Z
#endif

#define CPU_HZ 120000000u
#define PERIOD (CPU_HZ / AXIS_FAST_HZ)
_Static_assert(CPU_HZ % AXIS_FAST_HZ == 0, "timer divider");
#if defined(GD_EDGE) && !defined(GD_FULL_A)
#ifndef GD_ZERO
#error Requires one-shot neutral test
#endif
enum { EDGE_WORDS=12 };
typedef struct {
    uint32_t seq;
    uint16_t trigger, stamp; // bit15 POEN at fast-loop exit, bit14 POEN at next ADC IRQ
    uint16_t raw[EDGE_WORDS];
} edge_row_t;
_Static_assert(sizeof(edge_row_t)==32 && GD_TOP==6000, "edge timing");
volatile edge_row_t gd_edge_rows[116];
volatile unsigned gd_edge_count;
static unsigned edge_seq, edge_prev, edge_stamp;
#else
enum { EDGE_WORDS=0 };
#endif
#ifdef GD_FULL_A
#ifdef GD_SCOPE_A
enum { NS=125, SCAN_COUNT=3*NS, NR=28 };
typedef struct {
    uint16_t cmp[6], bc[2], a[NS], tick;
} scope_row_t;
_Static_assert(sizeof(scope_row_t)==268,"scope layout");
volatile scope_row_t gd_scope_rows[NR];
volatile unsigned scope_count;
#include "kth_hold.h"
volatile kth_hold_t gd_kth_hold;
static uint16_t history[3][3];
#else
#if !defined(GD_ZERO) || !defined(GD_EDGE10)
#error Fixed zero only
#endif
enum { NS=100, SCAN_COUNT=3*NS };
volatile uint16_t gd_full_rows[16][100];
#endif
volatile unsigned gd_full_info[6];
static unsigned full_tick,full_base,full_aux,full_run;
#else
enum { SCAN_COUNT=EDGE_WORDS+3 };
#endif
static volatile uint16_t scans[SCAN_COUNT];
static volatile uint16_t analog[6];
static kth_sample_t latest;
volatile uint32_t gd_peak_cycles, gd_overruns, gd_dma_errors, gd_reset_flags;
volatile uint32_t gd_stage, gd_gate_failure; // first failure since reset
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
    if (!(latest.usable & (1u << i))) return false;
    *angle = latest.channel[i].raw;
    return true;
}
static bool board_read_offaxis_a(uint16_t *raw) { return board_read(KTH_A,raw); }
static bool board_read_offaxis_b(uint16_t *raw) { return board_read(KTH_B,raw); }
static bool board_read_secondary(uint16_t *raw) { return board_read(KTH_C,raw); }
static void read_enc(axis_encoder_fb_t *fb)
{
    encoder_input_read(fb);
    fb->pair.fresh=latest.valid&3;
    fb->pair.secondary_fresh=(latest.valid>>2)&1;
#ifdef GD_CONSOLE
    if(latest.channel[KTH_A].config_status!=KTH_OK)fb->pair.fresh&=2;
    if(latest.channel[KTH_B].config_status!=KTH_OK)fb->pair.fresh&=1;
    if(latest.channel[KTH_C].config_status!=KTH_OK)fb->pair.secondary_fresh=0;
#endif
    fb->pair.a_ticks=latest.channel[KTH_A].last_good_cycles;
    fb->pair.b_ticks=latest.channel[KTH_B].last_good_cycles;
}
#ifdef GD_ZERO
void gd_zero_adc(uint16_t codes[3])
{
    for (unsigned i=0;i<3;i++) codes[i]=analog[i];
}
#endif
static void currents(axis_phase_current_t *out)
{
    const float scale = 1.f/GD_CODES_PER_A;
    out->ia = (2048.f - analog[0]) * scale;
    out->ib = (2048.f - analog[1]) * scale;
    out->ic = (2048.f - analog[2]) * scale;
}
static float bus(void) { return analog[3] * (3.3f * 31.f / 4095.f); }
static float motor(void) {
    return gd_motor_temp(analog[4],GD_MOTOR_R25);
}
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
#ifdef GD_KTH_FAST_RTT
    (void)enable;
    gd_gate_off();
    return;
#endif
    if (!enable) {
        gd_gate_off();
        return;
    }
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    gd_gate_result_t pre=GATE_OK;
    if (gd_stage!=3) pre=GATE_STAGE;
    else if (trip!=AXIS_FAULT_NONE) pre=GATE_TRIPPED;
#ifdef GD_CONSOLE
    else if (!gd_ident_active() && !gd_axis_permit()) pre=GATE_INACTIVE;
    // Sensor availability is reported upstream. Valid overtemperature remains local.
#elif defined(GD_SWEEP)
    else if (!gd_sweep_active()) pre=GATE_INACTIVE;
    else if (!isfinite(motor())) pre=GATE_MOTOR_NTC;
    else if (!isfinite(driver())) pre=GATE_DRIVER_NTC;
#else
    else if (!BOARD_COMMISSIONED) pre=GATE_LOCKED;
#endif
    gd_gate_result_t result=gd_gate_arm_checked(pre);
    if (result!=GATE_OK) {
        shut_down(AXIS_FAULT_CONFIG);
        if (!gd_gate_failure) gd_gate_failure=result;
    }
    __set_PRIMASK(mask);
}
static axis_fault_t reason(void)
{
    return (TIMER_INTF(TIMER0) & TIMER_INTF_BRKIF) ? AXIS_FAULT_BREAK : trip;
}
static axis_pwm_duty_t previous;
static gd_plan_t current_plan;
#ifdef GD_DYNAMIC_PAIR
#include "gd_offset.h"
static volatile uint16_t end_code[3];
static void select_pair(gd_plan_t p)
{
    ADC_ISQ(ADC0)=gd_pair_sequence(p.first,p.third);
    ADC_ISQ(ADC1)=gd_pair_sequence(p.second,p.first);
    current_plan=p;
}

void gd_offset_select(bool spare)
{
    // Called only after conversion completion with the bridge disabled.
    gd_plan_t p=current_plan;
    p.first=spare ? GD_SPARE : GD_PRIMARY;
    p.second=GD_FIXED;
    p.third=spare ? GD_PRIMARY : GD_SPARE;
    p.paired=true;
    select_pair(p);
}
bool gd_pair_read(axis_phase_current_t *out,axis_rebuild_t missing)
{
    if (!current_plan.paired || current_plan.third!=(unsigned)missing) return false;
    const float scale=1.f/GD_CODES_PER_A;
    *out=(axis_phase_current_t){(2048.f-end_code[0])*scale,
        (2048.f-end_code[1])*scale,(2048.f-end_code[2])*scale};
    return true;
}
#ifdef GD_DUAL_BENCH
typedef struct { uint16_t b,c,b2,c2,tick,dual; } dual_row_t;
#ifdef GD_ENC_HOLD
#include "axis_current_loop.h"
// Idle and hold are mutually exclusive. Read the idle block before arming.
typedef struct { uint16_t b,c; int16_t id_centi_a; } hold_row_t;
volatile union { dual_row_t idle[512]; hold_row_t hold[1000]; } gd_enc_log;
#define gd_dual_rows gd_enc_log.idle
volatile uint32_t gd_enc_stats[16]; // ticks, sequence gaps, fallback, reserved, B/C status bins
static void capture_enc_hold(void)
{
    static uint32_t previous;
    if (!pwm_state() || !gd_drag_sample || !gd_scope_holding()) return;
    const unsigned n=gd_enc_stats[0];
    if (n>=1000) { ++gd_enc_stats[1]; return; }
    if (n && latest.sequence-previous!=1u) ++gd_enc_stats[1];
    previous=latest.sequence;
    for (unsigned ch=0;ch<2;ch++) {
        unsigned st=latest.channel[KTH_B+ch].status;
        ++gd_enc_stats[4+6*ch+(st<6 ? st : 5)];
    }
    float id=axis_current_measured_a.d;
    gd_enc_log.hold[n]=(hold_row_t){latest.channel[KTH_B].raw,latest.channel[KTH_C].raw,
        (int16_t)(id*100.f+(id>=0.f?.5f:-.5f))};
    gd_enc_stats[0]=n+1;
}
#else
volatile dual_row_t gd_dual_rows[512];
#endif
volatile unsigned gd_dual_count;
static void capture_pair(void)
{
    static unsigned tick,on_ticks;
    ++tick;
    bool on=pwm_state();
    if (on && ++on_ticks==1) gd_dual_count=0;
#ifdef GD_ENC_HOLD
    if (on) {
        if (!current_plan.paired) ++gd_enc_stats[2];
        return;
    }
#endif
    if (gd_dual_count>=512 || (on ? (!gd_scope_holding() || on_ticks<2200) :
        (tick<12000 || on_ticks || gd_sweep_active()))) return;
    gd_dual_rows[gd_dual_count]=(dual_row_t){analog[1],analog[2],end_code[1],end_code[2],
        (uint16_t)tick,current_plan.paired};
    gd_dual_count++;
}
#endif
#endif
static void preload(gd_plan_t p)
{
    // M1/M2/M3 are wired to CH2/CH1/CH0 respectively.
    TIMER_CH2CV(TIMER0) = p.cmp[0];
    TIMER_CH1CV(TIMER0) = p.cmp[1];
    TIMER_CH0CV(TIMER0) = p.cmp[2];
#ifdef GD_FULL_A
    // ADC1 protection sequence is fixed independently of PWM.
#elif defined(GD_PAIR_TEST)
    // [A,B], [C,A], [A,B], [C,A] on the two ADCs. No shared pin at a given rank.
    const uint32_t x=p.first | (p.third<<5), y=p.second | (p.first<<5);
    ADC_ISQ(ADC0)=(3u<<20)|x|(x<<10);
    ADC_ISQ(ADC1)=(3u<<20)|y|(y<<10);
#else
#ifdef GD_DYNAMIC_PAIR
    if (p.paired) {
        select_pair(p);
        return;
    }
#endif
    ADC_ISQ(ADC0) = gd_sequence(p.first,p.third);
    // ADC1 rank 2 pads the paired scan. Watchdog remains active on it.
    ADC_ISQ(ADC1) = gd_sequence(p.second,p.first);
#endif
    current_plan = p;
}
static void pwm_write(const axis_pwm_duty_t *d)
{
    gd_plan_t plan;
#ifdef GD_ZERO
    if (d->duty_a!=.5f || d->duty_b!=.5f || d->duty_c!=.5f) {
        shut_down(AXIS_FAULT_CONFIG);
        return;
    }
#endif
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
#if defined(GD_ADC_TEST) || defined(GD_BURST) || defined(GD_PAIR_TEST) || defined(GD_KTH_FAST_RTT)
    _Static_assert(!BOARD_COMMISSIONED, "isolated ADC test only");
    TIMER_CHCTL2(TIMER0)=0;
    pins_off();
#else
    TIMER_CHCTL2(TIMER0) = TIMER_CHCTL2_CH0EN | TIMER_CHCTL2_CH0NEN |
                           TIMER_CHCTL2_CH1EN | TIMER_CHCTL2_CH1NEN |
                           TIMER_CHCTL2_CH2EN | TIMER_CHCTL2_CH2NEN;
#endif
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
#if defined(GD_SWEEP) || defined(GD_CONSOLE)
    // Timer idle state is low, automatic output enable disabled.
    if (!pwm_state() && !(TIMER_CCHP(TIMER0)&TIMER_CCHP_OAEN)) {
#else
    if (BOARD_COMMISSIONED) {
#endif
        gpio_init(GPIOA,GPIO_MODE_AF_PP,GPIO_OSPEED_50MHZ,GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10);
        gpio_init(GPIOB,GPIO_MODE_AF_PP,GPIO_OSPEED_50MHZ,GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15);
    }
}

// TIMER0 TRGO -> TIMER2 ITI0. One internal pulse per current sample.
// ADC clock = timer / 4. Two inserted conversions take 2*26 ADC clocks,
// then three regular conversions take 3*68. No timer IRQ or output pin.
static void init_aux_trigger(void)
{
    rcu_periph_clock_enable(RCU_TIMER2);
    timer_deinit(TIMER2);
    TIMER_CTL0(TIMER2) = TIMER_CTL0_SPM;
    TIMER_PSC(TIMER2) = 0;
    TIMER_CAR(TIMER2) = PERIOD-401;
    // CH0 triggers auxiliary ADC, CH1..3 schedule encoder frames.
    TIMER_CHCTL0(TIMER2) = TIMER_OC_MODE_PWM1;
    // Auxiliary ADC trigger belongs to the ADC, including builds without SPI DMA.
    _Static_assert(3800 > 3*68*6+401, "auxiliary conversion budget");
    TIMER_CH0CV(TIMER2) = PERIOD-3800;
    TIMER_SWEVG(TIMER2) = TIMER_SWEVG_UPG;
    TIMER_INTF(TIMER2) = 0;
    timer_master_output_trigger_source_select(TIMER2,TIMER_TRI_OUT_SRC_O0CPRE);
    TIMER_SMCFG(TIMER2) = TIMER_SMCFG_TRGSEL_ITI0 | TIMER_SLAVE_MODE_EVENT;
}

static bool init_scan(void)
{
    _Static_assert(PERIOD == 2*GD_TOP, "center aligned timer period");
    rcu_periph_clock_enable(RCU_ADC0);
    rcu_periph_clock_enable(RCU_ADC1);
    rcu_periph_clock_enable(RCU_DMA0);
#if defined(GD_PAIR_TEST) || defined(GD_DYNAMIC_PAIR)
    rcu_adc_clock_config(RCU_CKADC_CKAPB2_DIV6);
#else
    rcu_adc_clock_config(RCU_CKADC_CKAPB2_DIV4);
#endif
    gpio_init(GPIOA, GPIO_MODE_AIN, GPIO_OSPEED_MAX, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3);
    gpio_init(GPIOB, GPIO_MODE_AIN, GPIO_OSPEED_MAX, GPIO_PIN_0|GPIO_PIN_1);
    adc_deinit(ADC0);
    adc_deinit(ADC1);
#ifdef GD_FULL_A
    adc_mode_config(ADC_MODE_FREE);
#else
    adc_mode_config(ADC_DAUL_INSERTED_PARALLEL);
#endif
    uint16_t low, high;
    if (!gd_window(axis_cfg.hw_overcurrent_a,&low,&high) ||
        !(axis_cfg.hw_overcurrent_a>axis_current_cfg.current_limit_a)) return false;
    const uint32_t units[]={ADC0,ADC1};
    for (unsigned i=0;i<2;i++) {
        uint32_t adc=units[i];
        adc_special_function_config(adc, ADC_SCAN_MODE, ENABLE);
        adc_resolution_config(adc, ADC_RESOLUTION_12B);
        adc_data_alignment_config(adc, ADC_DATAALIGN_RIGHT);
#ifdef GD_FULL_A
        if (i) {
#ifdef GD_SCOPE_A
            // B,C for control. C padding keeps the auxiliary trigger timing unchanged.
            adc_channel_length_config(adc,ADC_INSERTED_CHANNEL,4);
            adc_inserted_channel_config(adc,0,1,ADC_SAMPLETIME_13POINT5);
            adc_inserted_channel_config(adc,1,2,ADC_SAMPLETIME_13POINT5);
            adc_inserted_channel_config(adc,2,2,ADC_SAMPLETIME_13POINT5);
#else
            // ABC every 100 us. Rotate the fourth auxiliary input.
            adc_channel_length_config(adc,ADC_INSERTED_CHANNEL,4);
            for (unsigned ch=0;ch<3;ch++)
                adc_inserted_channel_config(adc,ch,ch,ADC_SAMPLETIME_13POINT5);
#endif
            adc_inserted_channel_config(adc,3,8,ADC_SAMPLETIME_55POINT5);
            adc_inserted_channel_config(adc,3,9,ADC_SAMPLETIME_55POINT5);
            adc_inserted_channel_config(adc,3,3,ADC_SAMPLETIME_55POINT5);
            adc_external_trigger_source_config(adc,ADC_INSERTED_CHANNEL,ADC0_1_EXTTRIG_INSERTED_T0_TRGO);
        }
#else
#ifdef GD_PAIR_TEST
        // 20 MHz, (28.5 + 12.5) cycles per rank, 4.10 us pair spacing.
        adc_channel_length_config(adc,ADC_INSERTED_CHANNEL,4);
        for (unsigned ch=0;ch<3;ch++)
            adc_inserted_channel_config(adc,0,ch,ADC_SAMPLETIME_28POINT5);
#else
        adc_channel_length_config(adc,ADC_INSERTED_CHANNEL,2);
        for (unsigned ch=0;ch<3;ch++)
            adc_inserted_channel_config(adc,0,ch,ADC_SAMPLETIME_13POINT5);
#endif
        adc_external_trigger_source_config(adc,ADC_INSERTED_CHANNEL,
            i ? ADC0_1_EXTTRIG_INSERTED_NONE : ADC0_1_EXTTRIG_INSERTED_T0_TRGO);
#endif
        adc_watchdog_threshold_config(adc,low,high);
        adc_watchdog_group_channel_enable(adc,ADC_INSERTED_CHANNEL);
        adc_enable(adc);
        for (unsigned j=0;j<12000;j++) __NOP();
        if (!wait_adc(adc,ADC_CTL1_RSTCLB) || !wait_adc(adc,ADC_CTL1_CLB)) return false;
    }
#ifdef GD_FULL_A
    // TIMER1 starts on TIMER0 TRGO. NS uniformly spaced internal triggers per PWM.
    rcu_periph_clock_enable(RCU_TIMER1);
    timer_deinit(TIMER1);
    TIMER_PSC(TIMER1)=0;
    TIMER_CAR(TIMER1)=PERIOD/NS-1;
    TIMER_CH1CV(TIMER1)=PERIOD/(2*NS);
    // Internal rising edge only. PA1 remains analog.
    TIMER_CHCTL0(TIMER1)=TIMER_OC_MODE_PWM1<<8;
    TIMER_CHCTL2(TIMER1)=TIMER_CHCTL2_CH1EN;
    TIMER_SWEVG(TIMER1)=TIMER_SWEVG_UPG;
    TIMER_INTF(TIMER1)=0;
    TIMER_SMCFG(TIMER1)=TIMER_SMCFG_TRGSEL_ITI0 | TIMER_SLAVE_MODE_EVENT;
    adc_channel_length_config(ADC0,ADC_REGULAR_CHANNEL,1);
#ifdef GD_SCOPE_A
    adc_regular_channel_config(ADC0,0,0,ADC_SAMPLETIME_7POINT5);
#else
    adc_regular_channel_config(ADC0,0,0,ADC_SAMPLETIME_13POINT5);
#endif
    adc_external_trigger_source_config(ADC0,ADC_REGULAR_CHANNEL,ADC0_1_EXTTRIG_REGULAR_T1_CH1);
    ADC_CTL0(ADC0) |= ADC_CTL0_RWDEN;
#else
    adc_channel_length_config(ADC0,ADC_REGULAR_CHANNEL,SCAN_COUNT);
#if defined(GD_EDGE) && !defined(GD_FULL_A)
    // Keep injected ranks, watchdog and acquisition times unchanged.
#ifdef GD_PHASE_A
    const unsigned channels=1;
#else
    const unsigned channels=3;
#endif
    for (unsigned i=0; i<EDGE_WORDS; i++)
        adc_regular_channel_config(ADC0,i,i%channels,ADC_SAMPLETIME_13POINT5);
#endif
    const uint8_t aux[]={3,8,9};
    for (unsigned i=0;i<3;i++)
        adc_regular_channel_config(ADC0,i+EDGE_WORDS,aux[i],ADC_SAMPLETIME_55POINT5);
    adc_external_trigger_source_config(ADC0,ADC_REGULAR_CHANNEL,ADC0_1_EXTTRIG_REGULAR_T2_TRGO);
#endif
    init_aux_trigger();
#ifndef GD_VPROBE
    kth_dma_init();
#endif
    dma_parameter_struct dma = {
        .periph_addr=(uint32_t)&ADC_RDATA(ADC0), .memory_addr=(uint32_t)scans,
        .memory_inc=DMA_MEMORY_INCREASE_ENABLE, .periph_inc=DMA_PERIPH_INCREASE_DISABLE,
        .periph_width=DMA_PERIPHERAL_WIDTH_16BIT, .memory_width=DMA_MEMORY_WIDTH_16BIT,
        .direction=DMA_PERIPHERAL_TO_MEMORY, .number=SCAN_COUNT, .priority=DMA_PRIORITY_HIGH
    };
    dma_deinit(DMA0, DMA_CH0);
    dma_init(DMA0,DMA_CH0,&dma);
    dma_circulation_enable(DMA0,DMA_CH0);
    dma_channel_enable(DMA0,DMA_CH0);
    adc_dma_mode_enable(ADC0);
    init_pwm();
    NVIC_SetPriority(ADC0_1_IRQn,0);
    NVIC_SetPriority(TIMER0_Channel_IRQn,2);
    NVIC_EnableIRQ(TIMER0_Channel_IRQn);
    NVIC_EnableIRQ(ADC0_1_IRQn);
    ADC_STAT(ADC0)=0;
    ADC_STAT(ADC1)=0;
#ifdef GD_FULL_A
    ADC_CTL0(ADC1) |= ADC_CTL0_WDEIE | ADC_CTL0_EOICIE;
    ADC_CTL0(ADC0) |= ADC_CTL0_WDEIE;
    if (!(ADC_CTL0(ADC0)&ADC_CTL0_RWDEN)) return false;
#else
    ADC_CTL0(ADC1) |= ADC_CTL0_WDEIE;
    ADC_CTL0(ADC0) |= ADC_CTL0_WDEIE | ADC_CTL0_EOICIE;
#endif
    const unsigned mask = ADC_CTL0_RWDEN|ADC_CTL0_IWDEN|ADC_CTL0_WDSC|ADC_CTL0_WDEIE;
    for (unsigned i=0;i<2;i++) {
        uint32_t adc=units[i];
        unsigned expected=ADC_CTL0_IWDEN|ADC_CTL0_WDEIE;
#ifdef GD_FULL_A
        if (!i) expected |= ADC_CTL0_RWDEN;
#endif
        if ((ADC_CTL0(adc)&mask)!=expected ||
            ADC_WDLT(adc)!=low || ADC_WDHT(adc)!=high) return false;
    }
    if (pwm_state() || (TIMER_CCHP(TIMER0)&TIMER_CCHP_OAEN)) return false;
    adc_external_trigger_config(ADC1,ADC_INSERTED_CHANNEL,ENABLE);
#ifndef GD_FULL_A
    adc_external_trigger_config(ADC0,ADC_INSERTED_CHANNEL,ENABLE);
#endif
    DMA_INTC(DMA0)=15u;
    adc_external_trigger_config(ADC0,ADC_REGULAR_CHANNEL,ENABLE);
    timer_enable(TIMER0);
    return true;
}

#if defined(GD_ID_DRAG) && !defined(GD_SCOPE_A)
#include "SEGGER_RTT.h"
static uint32_t drag_ring[1024];
static volatile unsigned drag_drops;
typedef struct {
    uint32_t us;
    int16_t id_ca,iq_ca;
#ifdef GD_DRAG_ABC
    uint16_t theta,a,b,c,valid,ref_ma;
#define DRAG_FORMAT "JScope_t4i2i2u2u2u2u2u2u2"
#define DRAG_SIZE 20
#else
    uint16_t theta,b,c,ref_ma;
#define DRAG_FORMAT "JScope_t4i2i2u2u2u2u2"
#define DRAG_SIZE 16
#endif
} drag_packet_t;
_Static_assert(sizeof(drag_packet_t)==DRAG_SIZE && AXIS_FAST_HZ==10000, "drag RTT layout");
static void report_drag(void)
{
#ifdef GD_DRAG_ABC
    // Preserve time and validity even when a frame is missing. Ignore stale raw values on the host.
    drag_packet_t row={.us=latest.sequence*100u,.a=latest.channel[KTH_A].raw,
        .b=latest.channel[KTH_B].raw,.c=latest.channel[KTH_C].raw,
        .valid=latest.valid,.ref_ma=UINT16_MAX};
#else
    if ((latest.valid&6u)!=6u) return;
    drag_packet_t row={.us=latest.sequence*100u,.b=latest.channel[KTH_B].raw,
        .c=latest.channel[KTH_C].raw,.ref_ma=UINT16_MAX};
#endif
    if (gd_drag_sample) {
        row.theta=axis_current_fb.theta_e;
        row.id_ca=(int16_t)(axis_current_measured_a.d*100.f);
        row.iq_ca=(int16_t)(axis_current_measured_a.q*100.f);
        row.ref_ma=(uint16_t)(axis_current_cmd.id*1000.f+.5f);
    }
    if (!SEGGER_RTT_WriteSkipNoLock(1,&row,sizeof row)) ++drag_drops;
}
#endif
#ifdef GD_KTH_FAST_RTT
#include "SEGGER_RTT.h"
#ifdef GD_ABC_CHECK
#include "kth_fixture.h"
#else
#ifdef GD_ABC_RAW
#define FAST_FORMAT "JScope_t4u2u2u2"
enum { FAST_MASK=7, FAST_BYTES=10 };
#else
#define FAST_FORMAT "JScope_t4u2u2"
enum { FAST_MASK=6, FAST_BYTES=8 };
#endif
_Static_assert(SEGGER_RTT_MAX_NUM_UP_BUFFERS>1, "JScope channel");
_Static_assert(1000000u % AXIS_FAST_HZ == 0, "integer microsecond ticks");
// 4 KiB buffer: about 41 ms at 10 kHz with 10-byte records.
static uint32_t fast_ring[1024];
volatile struct { uint32_t ticks, sent, full, invalid; } fast_rtt_stats;

static void report_fast_pair(void)
{
    ++fast_rtt_stats.ticks;
#ifdef GD_ABC_RAW
    // Passive fixture: keep the other two traces live if a sensor is absent.
    // A zero in a missing slot is a placeholder. gd_diag carries validity.
    unsigned mask=latest.valid & FAST_MASK;
    for (unsigned k=0;k<KTH_COUNT;k++)
        if (latest.channel[k].config_status!=KTH_OK) mask &= ~(1u<<k);
    if (mask!=FAST_MASK) ++fast_rtt_stats.invalid;
#else
    if ((latest.valid & FAST_MASK)!=FAST_MASK) { ++fast_rtt_stats.invalid; return; }
#endif
    uint32_t us=latest.sequence*(1000000u/AXIS_FAST_HZ);
    const uint16_t frame[]={(uint16_t)us,(uint16_t)(us>>16),
#ifdef GD_ABC_RAW
        (mask&1u)?latest.channel[KTH_A].raw:0,
        (mask&2u)?latest.channel[KTH_B].raw:0,
        (mask&4u)?latest.channel[KTH_C].raw:0};
#else
        latest.channel[KTH_B].raw,latest.channel[KTH_C].raw};
#endif
    _Static_assert(sizeof frame==FAST_BYTES, "JScope frame size");
    if (SEGGER_RTT_WriteSkipNoLock(1,frame,sizeof frame)) ++fast_rtt_stats.sent;
    else ++fast_rtt_stats.full;
}
#endif
#endif

static volatile bool busy;
#ifndef GD_FULL_A
static volatile bool primed;
#endif
static volatile uint32_t started;
volatile uint32_t gd_adc_to_fast_max;
static void stop_scan(axis_fault_t fault, unsigned stage)
{
    shut_down(fault);
    timer_disable(TIMER0);
    TIMER_SMCFG(TIMER2)=0;
    timer_disable(TIMER2);
    ADC_CTL0(ADC0) &= ~ADC_CTL0_EOICIE;
#ifdef GD_FULL_A
    ADC_CTL0(ADC1) &= ~ADC_CTL0_EOICIE;
    timer_disable(TIMER1);
#endif
    gd_stage=stage;
#ifndef GD_VPROBE
    kth_dma_abort();
#endif
    gd_diag[1] &= ~7u;
}

#ifdef GD_CONSOLE
// Same-bank FMC stalls instruction fetch. In idle, quiesce the trigger chain
// between the fast loop and the first SPI select, then re-prime from TRGO.
// The RTOS critical section spans one FMC operation, not the IAP transfer.
bool gd_flash_pause(void)
{
    if (!gd_stage) return true; // boot load, peripherals not initialized
    if (gd_stage!=3 || __get_IPSR() || __get_PRIMASK()) return false;
    taskENTER_CRITICAL();
    unsigned begin=kth_cycles();
    for (unsigned i=0; i<20000 && kth_cycles()-begin<PERIOD*5; ++i) {
        unsigned cnt=TIMER_CNT(TIMER2);
        if (cnt<2400 || cnt>5300 || busy || !primed) continue;
        __disable_irq();
        cnt=TIMER_CNT(TIMER2);
        if (gd_stage!=3 || reason()!=AXIS_FAULT_NONE || gd_ident_active() ||
            (TIMER_CCHP(TIMER0)&(TIMER_CCHP_POEN|TIMER_CCHP_OAEN))) {
            __enable_irq();
            break;
        }
        if (cnt>=2400 && cnt<=5300 && !busy && primed &&
            (TIMER_CTL0(TIMER2)&TIMER_CTL0_CEN) && (TIMER_CTL0(TIMER0)&TIMER_CTL0_CEN)) {
            TIMER_CTL0(TIMER0)&=~TIMER_CTL0_CEN;
            TIMER_SMCFG(TIMER2)=0;
            TIMER_CTL0(TIMER2)&=~TIMER_CTL0_CEN;
            kth_dma_abort();
            primed=false;
            __DSB();
            __enable_irq();
            return true;
        }
        __enable_irq();
    }
    taskEXIT_CRITICAL();
    return false;
}
bool gd_flash_resume(bool ok)
{
    if (!gd_stage) return ok;
    unsigned seq=gd_diag[0];
    __disable_irq();
    if (gd_stage==3 && !pwm_state() && reason()==AXIS_FAULT_NONE) {
        init_aux_trigger();
        kth_dma_init();
        TIMER_CTL0(TIMER0)|=TIMER_CTL0_CEN;
    }
    __enable_irq();
    unsigned begin=kth_cycles();
    for (unsigned i=0; i<20000 && gd_diag[0]==seq && gd_stage==3 &&
         kth_cycles()-begin<PERIOD*5; ++i) __NOP();
    bool recovered=gd_diag[0]!=seq && gd_stage==3 && !pwm_state() && reason()==AXIS_FAULT_NONE;
    if (!recovered && gd_stage==3) {
        __disable_irq();
        stop_scan(AXIS_FAULT_PWM_DEADLINE,5);
        __enable_irq();
    }
    taskEXIT_CRITICAL();
    return ok && recovered;
}
#endif

// Slow-task backstop for a stopped trigger. No motor command can restart sampling.
void gd_check_sampling(void)
{
#ifdef GD_ABC_CHECK
    fixture_report(gd_stage);
#endif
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
#ifdef GD_ADC_TEST
#include "gd_adc_lab.h"
#endif
#ifdef GD_PAIR_TEST
#include "gd_pair_test.h"
#endif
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
#ifdef GD_FULL_A
    if (!(b&ADC_STAT_EOIC) || gd_stage==5 || gd_stage==7) return;
    ADC_STAT(ADC1)=~ADC_STAT_EOIC;
    unsigned rem=DMA_CHCNT(DMA0,0);
    unsigned pos=(SCAN_COUNT-rem)%NS;
    unsigned cnt=TIMER_CNT(TIMER2);
    gd_full_info[0]=rem;
    gd_full_info[1]=cnt;
    gd_full_info[2]=TIMER_CNT(TIMER1);
    if (busy || cnt>=1800 || pos<3 || pos>14 ||
        (DMA_INTF(DMA0)&DMA_FLAG_ERR) || (SCAN_COUNT-rem)/NS!=full_tick%3) {
        gd_diag[16]=++gd_dma_errors;
        stop_scan(AXIS_FAULT_PWM_DMA,7);
        return;
    }
    DMA_INTC(DMA0)=15u;
#ifdef GD_SCOPE_A
    // A crest sample is independent of the B/C loop; retain it for offset and trip.
    analog[0]=scans[(full_tick%3)*NS];
    analog[1]=ADC_IDATA0(ADC1);
    analog[2]=ADC_IDATA1(ADC1);
#else
    analog[0]=ADC_IDATA0(ADC1);
    analog[1]=ADC_IDATA1(ADC1);
    analog[2]=ADC_IDATA2(ADC1);
#endif
    analog[3+full_aux]=ADC_IDATA3(ADC1);
    full_aux=(full_aux+1)%3;
    const unsigned aux_ch[]={3,8,9};
#ifdef GD_SCOPE_A
    ADC_ISQ(ADC1)=(3u<<20)|1u|(2u<<5)|(2u<<10)|(aux_ch[full_aux]<<15);
#else
    ADC_ISQ(ADC1)=(3u<<20)|(1u<<5)|(2u<<10)|(aux_ch[full_aux]<<15);
#endif
    // Take the last completed valley-to-valley period from the circular DMA.
    full_base=((full_tick+1)%3)*NS+(NS+1)/2;
    ++full_tick;
    if (full_tick<4) return;
    busy=true;
    started=kth_cycles();
#else
    if (!(a&ADC_STAT_EOIC) || gd_stage==5 || gd_stage==7) return;
    ADC_STAT(ADC0) = ~ADC_STAT_EOIC;
    ADC_STAT(ADC1) = ~ADC_STAT_EOIC;
    if (busy || !(b&ADC_STAT_EOIC)) {
        gd_diag[15] = ++gd_overruns;
        stop_scan(AXIS_FAULT_PWM_DEADLINE,5);
        return;
    }
#if defined(GD_EDGE) && !defined(GD_FULL_A)
    // Advance the aperture between scans, never change the protection trigger.
    // CH0 is unbuffered. Never reprogram it near or after a compare.
    if (TIMER_CNT(TIMER2)>=1800u) {
        stop_scan(AXIS_FAULT_PWM_DEADLINE,5);
        return;
    }
    edge_prev=TIMER_CH0CV(TIMER2);
#ifdef GD_PHASE_A
    // 12 A samples followed by the same three auxiliary ranks.
    static const uint16_t start_ticks[]={2100,3200,4300,5400,6500,7600,8660,2450};
    _Static_assert(8660+91+12*104+3*272<PERIOD-401, "A scan budget");
    TIMER_CH0CV(TIMER2)=start_ticks[edge_seq&7u]+13u*((edge_seq>>3)&7u);
#else
    TIMER_CH0CV(TIMER2)=GD_ADVANCE+GD_TOP/2+GD_TOP*(edge_seq&1u)
                         -756u+13u*((edge_seq>>1)%24u);
#endif
    ++edge_seq;
#endif
    // First TRGO only primes the pipeline. No previous encoder data exists.
    if (!primed) {
        // Before TIMER2 CH0 triggers the first complete regular group, discard
        // any startup DMA residue. Never rotate channels based on their values.
        DMA_CHCTL(DMA0,0) &= ~DMA_CHXCTL_CHEN;
        DMA_CHMADDR(DMA0,0) = (uintptr_t)scans;
        DMA_CHCNT(DMA0,0) = SCAN_COUNT;
        DMA_INTC(DMA0) = 15u;
        DMA_CHCTL(DMA0,0) |= DMA_CHXCTL_CHEN;
        primed=true;
        return;
    }
    busy=true;
    started=kth_cycles();
    analog[current_plan.first]=ADC_IDATA0(ADC0);
    analog[current_plan.second]=ADC_IDATA0(ADC1);
    analog[current_plan.third]=ADC_IDATA1(ADC0);
#ifdef GD_DYNAMIC_PAIR
    if (current_plan.paired) {
        end_code[current_plan.first]=ADC_IDATA3(ADC0);
        end_code[current_plan.second]=ADC_IDATA3(ADC1);
        end_code[current_plan.third]=analog[current_plan.third];
    }
#endif
#ifdef GD_PAIR_TEST
    gd_pair_record();
#endif
#ifdef GD_ADC_TEST
    adc_lab_step();
#endif
#endif
    // Dedicated deferred IRQ; TIMER0 CC interrupt sources stay masked.
    NVIC_SetPendingIRQ(TIMER0_Channel_IRQn);
}

void TIMER0_Channel_IRQHandler(void)
{
    if (!busy || gd_stage==5 || gd_stage==7) return;
#ifdef GD_FULL_A
    bool was_on=pwm_state();
#else
    // Prefetched ahead of this current sample. Never wait for SPI or the auxiliary ADC.
    unsigned flags=DMA_INTF(DMA0);
    if ((flags & DMA_FLAG_ERR) || !(flags & DMA_FLAG_FTF) || DMA_CHCNT(DMA0,0)!=SCAN_COUNT) {
        gd_diag[16]=++gd_dma_errors;
        stop_scan(AXIS_FAULT_PWM_DMA,7);
        return;
    }
    for (unsigned i=0;i<3;i++) analog[i+3]=scans[i+EDGE_WORDS];
#if defined(GD_EDGE) && !defined(GD_FULL_A)
    // Previous regular block, before this period's first possible trigger.
    if (gd_edge_count<116) {
        unsigned stamp=edge_stamp | (pwm_state()?0x4000u:0);
        unsigned slot=gd_edge_count;
        if (!slot && !(stamp&0xc000u)) slot=(edge_seq-2u)%16u;
        else if (!slot) slot=16;
        volatile edge_row_t *row=&gd_edge_rows[slot];
        row->trigger=edge_prev;
        row->stamp=stamp;
        for (unsigned k=0;k<EDGE_WORDS;k++) row->raw[k]=scans[k];
        row->seq=edge_seq-1u;
        if (slot>=16) gd_edge_count=slot+1;
    }
#endif
    DMA_INTC(DMA0)=15u;
#endif
#ifndef GD_VPROBE
    kth_dma_take(&latest);
#endif
    unsigned latency=kth_cycles()-started;
    if (latency>gd_adc_to_fast_max) gd_adc_to_fast_max=latency;
#ifdef GD_DUAL_BENCH
    capture_pair();
#endif
    axis_fast_loop();
#ifdef C3_RTT_OBS
    axis_rtt_obs_emit();
#endif
#ifdef GD_ENC_HOLD
    capture_enc_hold();
#endif
#if defined(GD_ID_DRAG) && !defined(GD_SCOPE_A)
    report_drag();
#endif
#if defined(GD_KTH_FAST_RTT) && !defined(GD_ABC_CHECK)
    report_fast_pair();
#endif
#ifdef GD_FULL_A
#ifdef GD_SCOPE_A
    // At crest k, the most recent completed valley-to-valley window straddles
    // crest k-1. Its compare values were computed at k-3 and k-2.
    static uint16_t prev_bc[2];
    unsigned n=full_run;
    kth_hold_tick(&gd_kth_hold,&latest,was_on && pwm_state() && gd_drag_sample &&
                  gd_scope_holding());
    if (was_on && pwm_state()) ++full_run;
    bool idle=!was_on && !pwm_state() && !full_run && !gd_sweep_active();
    bool grab=idle && full_tick>=16000 && full_tick<16000+NR;
    if (was_on && pwm_state()) {
        unsigned begin=gd_drag_sample ? 2400 : 30;
        grab=n>=begin && n<begin+NR;
        if (n==begin) scope_count=0;
    }
    if (grab && scope_count<NR) {
        volatile scope_row_t *row=&gd_scope_rows[scope_count];
        for(unsigned j=0;j<3;j++){
            row->cmp[j]=history[0][j];
            row->cmp[3+j]=history[1][j];
        }
        row->bc[0]=prev_bc[0]; row->bc[1]=prev_bc[1];
        row->tick=idle ? full_tick : n;
        unsigned src=full_base;
        for(unsigned k=0;k<NS;k++){
            row->a[k]=scans[src];
            if(++src==SCAN_COUNT)src=0;
        }
        scope_count++;
    }
    for(unsigned j=0;j<3;j++){
        history[0][j]=history[1][j];
        history[1][j]=history[2][j];
        history[2][j]=current_plan.cmp[j];
    }
    prev_bc[0]=analog[1];prev_bc[1]=analog[2];
    gd_full_info[5]=full_run;
#else
    unsigned slot=16;
    if (!was_on && !pwm_state() && !full_run && !gd_sweep_active()) {
        slot=full_tick%8;
        gd_full_info[3]=full_tick;
    }
    if (was_on && pwm_state() && ++full_run>=3 && full_run<11)
        slot=8+full_run-3;
    if (slot<16) {
        unsigned source=full_base;
        for (unsigned k=0;k<100;k++) {
            gd_full_rows[slot][k]=scans[source];
            if (++source==SCAN_COUNT) source=0;
        }
        if (slot>=8) gd_full_info[4]=slot-7;
    }
    gd_full_info[5]=full_run;
#endif
#endif
#if defined(GD_EDGE) && !defined(GD_FULL_A)
    edge_stamp=TIMER_CNT(TIMER2) | (pwm_state()?0x8000u:0);
#endif
#ifndef GD_VPROBE
    uint32_t status = latest.valid;
    for (unsigned i=0; i<KTH_COUNT; ++i) {
        const kth_channel_t *ch = &latest.channel[i];
        gd_diag[2+i] = ch->raw;
        gd_diag[5+i] = ch->status==KTH_DISABLED ? 0 : latest.sequence - ch->good;
        status |= (uint32_t)ch->config_status << (8*(i+1));
    }
#ifdef GD_ABC_CHECK
    fixture_tick(&latest);
#else
    kth_window_tick(&latest);
#endif
    gd_diag[1] = status;
#endif
    for (unsigned i=0; i<6; ++i) gd_diag[8+i] = analog[i];
    unsigned cycles = kth_cycles() - started;
    if (cycles >= PERIOD && gd_stage!=5) {
        gd_diag[15] = ++gd_overruns;
        stop_scan(AXIS_FAULT_PWM_DEADLINE,5);
    }
    if (cycles > gd_peak_cycles) gd_peak_cycles = cycles;
    gd_diag[14] = gd_peak_cycles;
#ifdef GD_VPROBE
    ++gd_diag[0];
#else
    gd_diag[0] = latest.sequence;
#endif
    if (gd_stage==5) gd_diag[1] &= ~7u;
    busy=false;
}

#ifdef GD_BURST
#include "gd_burst.h"
#endif
void Peripherals_Init(void)
{
#ifdef C3_RTT_OBS
    axis_rtt_obs_init();
#endif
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
#ifdef GD_BURST
    if (!burst_capture()) { gd_stage=4; return; }
#endif
#ifndef GD_VPROBE
    kth_bus_init();
    while (kth_cycles()-start < CPU_HZ/40u) {}
    for (unsigned i=0; i<KTH_COUNT; ++i) {
        kth_channel_t *ch = &latest.channel[i];
        static const uint8_t planes[] = {GD_KTH_A_AXIS, GD_KTH_B_AXIS, GD_KTH_C_AXIS};
        if (!GD_KTH_ENABLE_A && i==KTH_A) {
            ch->axis=0xff;
            ch->config_status=KTH_DISABLED;
        } else ch->config_status = kth_setup_axis(i,planes[i],&ch->axis);
#ifdef GD_PLANE_TEST
        if (ch->config_status==KTH_OK) {
            uint8_t gain, trim, cal;
            if (kth_read_reg(i,0x11,&gain)==KTH_OK && kth_read_reg(i,0x12,&trim)==KTH_OK &&
                kth_read_reg(i,0x16,&cal)==KTH_OK)
                gd_planes[i]=ch->axis | ((uint32_t)gain<<8) | ((uint32_t)trim<<16) | ((uint32_t)cal<<24);
        }
#endif
        gd_diag[17] |= (uint32_t)ch->axis << (8*i);
    }
#else
    while (kth_cycles()-start < CPU_HZ/40u) {}
#endif
    gd_stage = 2;
#ifdef GD_ABC_CHECK
    // Every SPI slot runs even if one chip failed its startup register checks.
    gd_stage=3;
#elif defined(GD_KTH_FAST_RTT)
    if (
#ifndef GD_ABC_RAW
        (GD_KTH_ENABLE_A && latest.channel[KTH_A].config_status!=KTH_OK) ||
        latest.channel[KTH_B].config_status!=KTH_OK ||
        latest.channel[KTH_C].config_status!=KTH_OK ||
#endif
        SEGGER_RTT_ConfigUpBuffer(1,FAST_FORMAT,fast_ring,sizeof fast_ring,
                                  SEGGER_RTT_MODE_NO_BLOCK_SKIP)!=0) {
        gd_stage=4;
        return;
    }
    gd_stage=3; // no CAN peripheral in this passive capture image
#else
#if defined(GD_ID_DRAG) && !defined(GD_SCOPE_A)
    if (SEGGER_RTT_ConfigUpBuffer(1,DRAG_FORMAT,drag_ring,
            sizeof drag_ring,SEGGER_RTT_MODE_NO_BLOCK_SKIP)!=0) {
        gd_stage=4;
        return;
    }
#endif
    gd_stage = gd_can_init() ? 3 : 6;
#endif
    if (!init_scan()) {
        trip = AXIS_FAULT_CONFIG;
        gd_stage = 4;
    }
}
