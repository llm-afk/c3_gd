#include "gd_plan.h"
#include "axis_offset_check.h"
#include "axis_trace.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static uint32_t cchp, event, flags, ctl, stat[2], adc[2];
#define TIMER_CCHP(t) cchp
#define TIMER_SWEVG(t) event
#define TIMER_INTF(t) flags
#define TIMER_CTL0(t) ctl
#define ADC_STAT(i) stat[i]
#define ADC_CTL0(i) adc[i]
enum { ADC0=0, ADC1=1, TIMER_CCHP_POEN=1<<15, TIMER_CCHP_OAEN=1<<14,
       TIMER_CCHP_IOS=1<<10, TIMER_CCHP_DTCFG=255, TIMER_SWEVG_BRKG=128,
       TIMER_INTF_BRKIF=128, TIMER_CTL0_CEN=1, ADC_STAT_WDE=1,
       ADC_CTL0_WDEIE=64, ADC_CTL0_IWDEN=1<<22 };
#include "gd_gate.h"

int main(void)
{
    assert(GD_TOP==4000 && IDENT_SAMPLES==640 && IDENT_DECIMATION==60);
    assert(offset_peak_ok(1.4f) && offset_peak_ok(2.f) && !offset_peak_ok(2.01f));
    assert(!offset_peak_ok(NAN) && !offset_peak_ok(INFINITY));
    assert(offset_window_ok(.64f,.41f) && offset_window_ok(1.f,.60f));
    assert(!offset_window_ok(1.01f,.1f) && !offset_window_ok(.2f,.61f));
    assert(!offset_window_ok(NAN,.1f) && !offset_window_ok(.1f,NAN));
    uint16_t lo,hi;
    assert(gd_window(40,&lo,&hi) && lo==1304 && hi==2792);
    assert(!gd_window(130,&lo,&hi) && !gd_window(NAN,&lo,&hi));
    assert(!gd_window(0,&lo,&hi));
    unsigned seen=0, count=0;
    for (int i=0;i<=40;i++) for (int j=0;j<=40;j++) for (int k=0;k<=40;k++) {
        axis_pwm_duty_t next={i/40.f,j/40.f,k/40.f},old={.7f,.2f,.5f};
        gd_plan_t p;
        bool ok=gd_plan(old,next,&p);
        int bad=(i>=39)+(j>=39)+(k>=39);
        assert(ok==(bad<2));
        if (!ok) continue;
        assert(p.first!=p.second && p.first!=p.third && p.second!=p.third);
        assert(p.first+p.second+p.third==3);
        unsigned margin[]={i>28?i:28,j>8?j:8,k>20?k:20};
        assert(margin[p.third]>=margin[p.first] && margin[p.third]>=margin[p.second]);
        unsigned s=gd_sequence(p.first,p.third);
        assert((s>>20)==1 && ((s>>10)&31)==p.first && ((s>>15)&31)==p.third);
        seen |= 1u<<p.third;
        count++;
    }
    assert(seen==7);
    gd_plan_t p;
    assert(!gd_plan((axis_pwm_duty_t){0},(axis_pwm_duty_t){NAN,0,0},&p));
    ctl=1;
    adc[0]=adc[1]=ADC_CTL0_WDEIE|ADC_CTL0_IWDEN;
    cchp=GD_DEAD|TIMER_CCHP_IOS;
    assert(!gd_gate_arm(false));
    for (int i=0;i<2;i++) {
        assert(gd_gate_arm(true));
        stat[i]=1;
        assert(!gd_gate_arm(true));
        stat[i]=0;
        adc[i]^=ADC_CTL0_WDEIE;
        assert(!gd_gate_arm(true));
        adc[i]^=ADC_CTL0_WDEIE;
    }
    assert(gd_gate_arm(true));
    gd_gate_break();
    assert(!(cchp&TIMER_CCHP_POEN) && event==128);
    flags=128;
    assert(!gd_gate_arm(true));
    flags=0;
    cchp|=TIMER_CCHP_OAEN;
    assert(!gd_gate_arm(true));
    printf("PASS GD 68921 PWM cases (%u valid), ADC pairing, watchdog, gate interlocks\n",count);
}
