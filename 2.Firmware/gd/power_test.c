#include "gd_plan.h"
#ifdef GD_DYNAMIC_PAIR
#include "gd_offset.h"
#endif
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
    assert(GD_TOP==6000 && IDENT_SAMPLES==640 && IDENT_DECIMATION==40);
    assert(offset_peak_ok(1.4f) && offset_peak_ok(2.f) && !offset_peak_ok(2.01f));
    assert(!offset_peak_ok(NAN) && !offset_peak_ok(INFINITY));
    assert(offset_window_ok(.64f,.41f) && offset_window_ok(1.f,.60f));
#ifdef GD_CONSOLE
    assert(offset_window_ok(2.f,.1f) && !offset_window_ok(2.001f,.1f));
#else
    assert(!offset_window_ok(1.01f,.1f));
#endif
#ifdef GD_DYNAMIC_PAIR
    for (unsigned tick = 0; tick <= GD_TOP; ++tick) {
        const float duty = tick / (float)GD_TOP;
        const bool fits = tick < GD_TOP - GD_PAIR_GUARD;
        assert(gd_three_phase_window((axis_pwm_duty_t){duty,.5f,.5f}) == fits);
        assert(gd_three_phase_window((axis_pwm_duty_t){.5f,duty,.5f}) == fits);
        assert(gd_three_phase_window((axis_pwm_duty_t){.5f,.5f,duty}) == fits);
    }
    assert(!gd_three_phase_window((axis_pwm_duty_t){.5f,NAN,.5f}));
    const axis_phase_current_t centered = gd_three_phase_current(
        (axis_phase_current_t){4,0,2}, (axis_phase_current_t){2,2,2});
    assert(centered.ia == 1 && centered.ib == -1 && centered.ic == 0);
    assert(offset_window_ok(.2f,.686f) && offset_window_ok(1.f,2.f));
    assert(!offset_window_ok(.2f,2.001f));
    assert(!offset_peak_ok(2.01f) && offset_peak_ok(2.f));
    axis_phase_current_t group={NAN,NAN,NAN};
    gd_offset_merge(&group,true,(axis_phase_current_t){.5f,1.f,1.f},
                                 (axis_phase_current_t){0.f,1.f,.5f});
    gd_offset_merge(&group,false,(axis_phase_current_t){.25f,.5f,.5f},
                                  (axis_phase_current_t){.75f,-1.f,-.25f});
#ifdef GD_SCOPE_A
    assert(group.ia==.25f && group.ib==-.25f && group.ic==.125f);
#else
    assert(group.ia==.5f && group.ib==-.25f && group.ic==.75f);
#endif
#else
    assert(!offset_window_ok(.2f,.61f));
#endif
    assert(!offset_window_ok(NAN,.1f) && !offset_window_ok(.1f,NAN));
    uint16_t lo,hi;
    assert(gd_window(40,&lo,&hi) && lo==1304 && hi==2792);
    assert(gd_window(105,&lo,&hi) && lo==94 && hi==4002);
#ifdef GD_CONSOLE
    assert(gd_window(108,&lo,&hi) && lo==38 && hi==4058);
    assert(!gd_window(108.01f,&lo,&hi) && !gd_window(NAN,&lo,&hi));
#else
    assert(!gd_window(105.01f,&lo,&hi) && !gd_window(NAN,&lo,&hi));
#endif
    assert(!gd_window(115,&lo,&hi));
    assert(!gd_window(130,&lo,&hi) && !gd_window(NAN,&lo,&hi));
    assert(!gd_window(0,&lo,&hi));
#ifdef GD_SCOPE_A
    puts("PASS GD bench AC / BC offset pairs");
    return 0;
#endif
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
        unsigned t=gd_sequence(p.second,p.first);
        assert((t>>20)==1 && ((t>>10)&31)==p.second && ((t>>15)&31)==p.first);
        assert(p.paired==(margin[p.first]<=34 && margin[p.second]<=34));
        unsigned x=gd_pair_sequence(p.first,p.third),y=gd_pair_sequence(p.second,p.first);
        assert(x>>20==3 && y>>20==3);
        for(unsigned r=0;r<4;r++) {
            unsigned a=(x>>(5*r))&31,b=(y>>(5*r))&31;
            assert(a!=b && a<3 && b<3);
            if(r==0 || r==3) assert(a==p.first && b==p.second);
        }
        seen |= 1u<<p.third;
        count++;
    }
    assert(seen==7);
    gd_plan_t p;
    assert(!gd_plan((axis_pwm_duty_t){0},(axis_pwm_duty_t){NAN,0,0},&p));
    axis_pwm_duty_t narrow={.91f,.95f,.1f},wide={.5f,.5f,.5f};
    assert(gd_plan(narrow,wide,&p) && !p.paired);
    assert(gd_plan(wide,narrow,&p) && !p.paired);
    assert(gd_plan(wide,wide,&p) && p.paired);
    ctl=1;
    adc[0]=adc[1]=ADC_CTL0_WDEIE|ADC_CTL0_IWDEN;
#if defined(GD_CONSOLE) && defined(GD_FD6288_ONLY)
    assert(GD_DEAD==0);
#else
    assert(GD_DEAD==60);
#endif
    cchp=(GD_DEAD^1u)|TIMER_CCHP_IOS;
    assert(gd_gate_arm_checked(GATE_OK)==GATE_CONFIG && !(cchp&TIMER_CCHP_POEN));
    cchp=GD_DEAD|TIMER_CCHP_IOS;
    for (unsigned k=GATE_STAGE;k<=GATE_LOCKED;k++) {
        assert(gd_gate_arm_checked(k)==k && !(cchp&TIMER_CCHP_POEN));
    }
    ctl=0; assert(gd_gate_arm_checked(GATE_OK)==GATE_TIMER_OFF); ctl=1;
    for (int i=0;i<2;i++) {
        assert(gd_gate_arm_checked(GATE_OK)==GATE_OK);
        stat[i]=1;
        assert(gd_gate_arm_checked(GATE_OK)==(i?GATE_ADC1_TRIP:GATE_ADC0_TRIP));
        assert(!(cchp&TIMER_CCHP_POEN));
        stat[i]=0;
        adc[i]^=ADC_CTL0_WDEIE;
        assert(gd_gate_arm_checked(GATE_OK)==(i?GATE_ADC1_IRQ:GATE_ADC0_IRQ));
        adc[i]^=ADC_CTL0_WDEIE;
        adc[i]^=ADC_CTL0_IWDEN;
        assert(gd_gate_arm_checked(GATE_OK)==(i?GATE_ADC1_WD:GATE_ADC0_WD));
        adc[i]^=ADC_CTL0_IWDEN;
    }
    assert(gd_gate_arm_checked(GATE_OK)==GATE_OK);
    gd_gate_break();
    assert(!(cchp&TIMER_CCHP_POEN) && event==128);
    flags=128;
    assert(gd_gate_arm_checked(GATE_OK)==GATE_BREAK);
    flags=0;
    cchp|=TIMER_CCHP_OAEN;
    assert(gd_gate_arm_checked(GATE_OK)==GATE_CONFIG);
    printf("PASS GD 68921 PWM cases (%u valid), ADC pairing, watchdog, gate interlocks\n",count);
}
