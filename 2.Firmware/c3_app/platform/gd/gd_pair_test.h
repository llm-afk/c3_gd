#pragma once
// ADC-only experiment. Preserve the original current and protection paths.
// Capture raw codes after 1 s warmup; compute the comb response offline.
#ifdef GD_SWEEP
#error Isolated input test only
#endif
_Static_assert(AXIS_FAST_HZ==10000 && BOARD_COMMISSIONED==0,"lab only");
volatile struct {
    uint32_t count,err,cfg,isq[2],sampt[2],first,last;
    uint16_t sample[640][6];
} gd_pair;
static void gd_pair_record(void)
{
    static unsigned skip=AXIS_FAST_HZ;
    if (skip) { --skip; return; }
    unsigned i=gd_pair.count;
    if (i>=640 || gd_pair.err) return;
    if (pwm_state() || TIMER_CHCTL2(TIMER0) || (GPIO_OCTL(GPIOA)&0x700u) ||
        (GPIO_OCTL(GPIOB)&0xe000u) || current_plan.first!=0 ||
        current_plan.second!=1 || current_plan.third!=2) {
        gd_pair.err=1;
        return;
    }
    if (!i) {
        gd_pair.first=kth_cycles();
        gd_pair.cfg=RCU_CFG0;
        gd_pair.isq[0]=ADC_ISQ(ADC0);
        gd_pair.isq[1]=ADC_ISQ(ADC1);
        gd_pair.sampt[0]=ADC_SAMPT1(ADC0);
        gd_pair.sampt[1]=ADC_SAMPT1(ADC1);
    }
    volatile uint16_t *r=gd_pair.sample[i];
    r[0]=analog[0]; r[1]=analog[1]; r[2]=analog[2];
    r[3]=ADC_IDATA2(ADC0); r[4]=ADC_IDATA2(ADC1); r[5]=ADC_IDATA3(ADC0);
    gd_pair.last=kth_cycles();
    gd_pair.count=i+1;
}
