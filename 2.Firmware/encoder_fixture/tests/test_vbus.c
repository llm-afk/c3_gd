#include "../fw/fixture_vbus.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

int main(void)
{
    fixture_lpf_t s = {0};
    assert(fixture_lpf_step(&s,1302) == 1302.f);
    float dip = fixture_lpf_step(&s,792);
    assert(dip > 1270.f && dip < 1272.f);
    // Simulated steps from about 32.53 V, with a 100 us sampling period.
    const unsigned steps[] = {792, 720, 3002};
    for (unsigned i=0;i<3;i++) {
        s = (fixture_lpf_t){0};
        fixture_lpf_step(&s,1302);
        unsigned ticks=0;
        float volts;
        do {
            volts=fixture_lpf_step(&s,steps[i])*(102.3f/4095.f);
            ticks++;
        } while (volts>20 && volts<70 && ticks<200);
        assert(ticks>1 && ticks<200);
        printf("step to %.2f V: %u ticks\n",steps[i]*102.3/4095,ticks);
    }
    double sum = 0;
    for (int i=0; i<1100; ++i) {
        unsigned adc = (unsigned)lround(2048 + 1000*sin(i*6.283185307179586/100));
        double y = fixture_lpf_step(&s,adc) - 2048;
        if (i>=100) sum += y*y;
    }
    double gain = sqrt(2*sum/1000)/1000;
    printf("100 Hz: %.5f (%.3f dB)\n",gain,20*log10(gain));
    assert(fabs(gain - sqrt(0.5)) < 0.001);
    return 0;
}
