#pragma once
// TIMER0 register operations shared with the host register model.
static inline void gd_gate_off(void)
{
    TIMER_CCHP(TIMER0) &= ~TIMER_CCHP_POEN;
}

static inline void gd_gate_break(void)
{
    gd_gate_off();
    TIMER_SWEVG(TIMER0) = TIMER_SWEVG_BRKG;
}

// Caller serializes this short check with the ADC IRQ and verifies board readiness.
typedef enum {
    GATE_OK, GATE_STAGE, GATE_TRIPPED, GATE_INACTIVE,
#ifdef GD_SWEEP
    GATE_MOTOR_NTC, GATE_DRIVER_NTC,
#endif
    GATE_LOCKED=6, GATE_BREAK, GATE_CONFIG, GATE_TIMER_OFF,
    GATE_ADC0_TRIP, GATE_ADC1_TRIP, GATE_ADC0_WD, GATE_ADC1_WD,
    GATE_ADC0_IRQ, GATE_ADC1_IRQ, GATE_POEN_READBACK
} gd_gate_result_t;

static inline gd_gate_result_t gd_gate_try(gd_gate_result_t pre)
{
    uint32_t cfg = TIMER_CCHP(TIMER0);
    if (pre != GATE_OK) return pre;
    if (TIMER_INTF(TIMER0)&TIMER_INTF_BRKIF) return GATE_BREAK;
    if ((cfg & (TIMER_CCHP_DTCFG | TIMER_CCHP_OAEN | TIMER_CCHP_IOS)) !=
        (GD_DEAD | TIMER_CCHP_IOS)) return GATE_CONFIG;
    if (!(TIMER_CTL0(TIMER0)&TIMER_CTL0_CEN)) return GATE_TIMER_OFF;
    if (ADC_STAT(ADC0)&ADC_STAT_WDE) return GATE_ADC0_TRIP;
    if (ADC_STAT(ADC1)&ADC_STAT_WDE) return GATE_ADC1_TRIP;
    if (!(ADC_CTL0(ADC0)&ADC_CTL0_IWDEN)) return GATE_ADC0_WD;
    if (!(ADC_CTL0(ADC1)&ADC_CTL0_IWDEN)) return GATE_ADC1_WD;
    if (!(ADC_CTL0(ADC0)&ADC_CTL0_WDEIE)) return GATE_ADC0_IRQ;
    if (!(ADC_CTL0(ADC1)&ADC_CTL0_WDEIE)) return GATE_ADC1_IRQ;
    TIMER_CCHP(TIMER0) = cfg | TIMER_CCHP_POEN;
#if defined(GD_FULL_A) || defined(GD_SHORT_BC)
    // Serialize the peripheral write under continuous DMA. No second arm.
    __DSB();
    if (TIMER_INTF(TIMER0)&TIMER_INTF_BRKIF) return GATE_BREAK;
    if (ADC_STAT(ADC0)&ADC_STAT_WDE) return GATE_ADC0_TRIP;
    if (ADC_STAT(ADC1)&ADC_STAT_WDE) return GATE_ADC1_TRIP;
#endif
    return (TIMER_CCHP(TIMER0)&TIMER_CCHP_POEN) ? GATE_OK : GATE_POEN_READBACK;
}

static inline gd_gate_result_t gd_gate_arm_checked(gd_gate_result_t pre)
{
    gd_gate_result_t result=gd_gate_try(pre);
    if (result!=GATE_OK) gd_gate_off();
    return result;
}
