#pragma once
// Isolated input-only build. Run once automatically, no host writes.
// Raw ADC0 A and C, ADC1 B and repeated A. Never modify control samples.
#ifdef GD_SWEEP
#error No bridge tests
#endif
enum { LAB_N=2048, LAB_PROFILES=10 };
static const uint8_t codes[LAB_PROFILES]={2,1,3,4,5,6,7,2,5,2};
typedef struct {
    uint32_t sampt[2], seq[2], count, rejects;
    int32_t sum[7], sq[7], ab,ac,bc,aa,lag,prev;
    int32_t lo[4], hi[4];
} lab_stats_t;
volatile struct {
    uint32_t done, guard, cfg, cycles;
    lab_stats_t stat[LAB_PROFILES];
    uint16_t trace[512][4];
} adc_lab;
static void adc_lab_step(void)
{
    static unsigned skip=10000;
    unsigned j=adc_lab.done;
    if (j>=LAB_PROFILES || adc_lab.guard) return;
    if (pwm_state() || TIMER_CHCTL2(TIMER0) || (GPIO_OCTL(GPIOA)&0x700u) ||
        (GPIO_OCTL(GPIOB)&0xe000u) || current_plan.first!=0 ||
        current_plan.second!=1 || current_plan.third!=2) {
        adc_lab.guard=1;
        return;
    }
    if (skip) { --skip; return; }
    volatile lab_stats_t *s=&adc_lab.stat[j];
    int x[7]={analog[0],analog[1],analog[2],ADC_IDATA1(ADC1),scans[0],scans[1],scans[2]};
    if (!s->count) {
        s->sampt[0]=ADC_SAMPT1(ADC0); s->sampt[1]=ADC_SAMPT1(ADC1);
        s->seq[0]=ADC_ISQ(ADC0); s->seq[1]=ADC_ISQ(ADC1);
        adc_lab.cfg=RCU_CFG0;
        if ((s->sampt[0]&511)!=73u*codes[j] || (s->sampt[1]&511)!=73u*codes[j]) {
            adc_lab.guard=2; return;
        }
    }
    for (unsigned k=0;k<7;k++) {
        if (k<4) {
            if (!j && s->count<512) adc_lab.trace[s->count][k]=x[k];
            if (!s->count || x[k]<s->lo[k]) s->lo[k]=x[k];
            if (!s->count || x[k]>s->hi[k]) s->hi[k]=x[k];
        }
        x[k]-=k==4 ? 1320 : 2048;
        if (x[k]<-1000 || x[k]>1000) { ++s->rejects; adc_lab.guard=3; return; }
        s->sum[k]+=x[k]; s->sq[k]+=x[k]*x[k];
    }
    s->ab+=x[0]*x[1]; s->ac+=x[0]*x[2]; s->bc+=x[1]*x[2]; s->aa+=x[0]*x[3];
    s->lag+=x[0]*s->prev; s->prev=x[0];
    if (++s->count==LAB_N) {
        adc_lab.done=++j;
        if (j<LAB_PROFILES) {
            // Both injected groups finished, regular trigger still >50 us away.
            unsigned mask=73u*codes[j];
            ADC_SAMPT1(ADC0)=(ADC_SAMPT1(ADC0)&~511u)|mask;
            ADC_SAMPT1(ADC1)=(ADC_SAMPT1(ADC1)&~511u)|mask;
            skip=64;
        }
    }
}
