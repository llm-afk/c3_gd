#include "gd_wave.h"
#include <assert.h>
#include <stdio.h>
int main(void)
{
    // Synthetic test values only. No motor, flux, resistance, inductance or pole count.
    profile_t p={.voltage=.25f,.hz=2,.trip=1,.ramp=AXIS_FAST_HZ/10,.hold=AXIS_FAST_HZ/20,.sweep=AXIS_FAST_HZ};
    const unsigned count=2*p.ramp+p.hold+p.sweep;
    for(int dir=-1;dir<=1;dir+=2) {
        p.hz=dir*2.f;
        sweep_t a={0},b={0};
        unsigned last=0;
        int total=0;
        for(unsigned i=0;i<=count;i++) {
            record_t x={0}, y={.a=i*71,.b=i*53,.c=i*19,.fresh=7};
            step(&a,&p,true,true,32,0,&x);
            step(&b,&p,true,true,32,0,&y);
            assert(x.request_pwm==(i<count) && x.request_pwm==y.request_pwm);
            if (!x.request_pwm) break;
            assert(x.phase==y.phase && x.duty.duty_a==y.duty.duty_a &&
                   x.duty.duty_b==y.duty.duty_b && x.duty.duty_c==y.duty.duty_c);
            total+=(int16_t)(x.phase-last);
            last=x.phase;
        }
        assert(dir*total>110000 && a.ended && b.ended);
    }
    for(int i=0;i<5;i++) {
        sweep_t s={.tick=100};
        record_t r={0};
        step(&s,&p,i!=0,i!=1,i==2?NAN:32,i==3?p.trip:i==4?NAN:0,&r);
        assert(s.ended && !r.request_pwm);
        step(&s,&p,true,true,32,0,&r);
        assert(!r.request_pwm);
    }
    puts("PASS host voltage sweep: both directions, raw independence, trip/abort/timeout, no restart");
}
