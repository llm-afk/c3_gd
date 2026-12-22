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
static inline bool gd_gate_arm(bool ready)
{
    uint32_t cfg = TIMER_CCHP(TIMER0);
    if (!ready || (TIMER_INTF(TIMER0)&TIMER_INTF_BRKIF) ||
        (cfg & (TIMER_CCHP_DTCFG | TIMER_CCHP_OAEN | TIMER_CCHP_IOS)) != (GD_DEAD | TIMER_CCHP_IOS) ||
        !(TIMER_CTL0(TIMER0)&TIMER_CTL0_CEN) ||
        ((ADC_STAT(ADC0)|ADC_STAT(ADC1)) & ADC_STAT_WDE) ||
        !(ADC_CTL0(ADC0)&ADC_CTL0_IWDEN) || !(ADC_CTL0(ADC1)&ADC_CTL0_IWDEN) ||
        !(ADC_CTL0(ADC0)&ADC_CTL0_WDEIE) || !(ADC_CTL0(ADC1)&ADC_CTL0_WDEIE)) {
        gd_gate_off();
        return false;
    }
    TIMER_CCHP(TIMER0) = cfg | TIMER_CCHP_POEN;
    return (TIMER_CCHP(TIMER0)&TIMER_CCHP_POEN) != 0;
}
