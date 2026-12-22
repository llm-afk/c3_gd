#include "axis_winding.h"
#include "axis_protection.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static const axis_resistance_motor_t motor = {
    .period_s=0.001f, .nominal_ohm=0.0458f, .ld_h=46.7e-6f,
    .lq_h=48.5e-6f, .flux_wb=0.00525f, .pole_pairs=16,
};

static axis_winding_t thermal;

static void observe(void)
{
    axis_resistance_loop();
    axis_winding_update(&thermal, &axis_resistance_output, &axis_resistance_cfg, motor.nominal_ohm, 25);
}

static uint32_t seed = 113;
static float noise(void)
{
    seed = seed*1664525u+1013904223u;
    return (float)(seed >> 8)/16777216.0f-0.5f;
}

// 与电流环分开验证观测器能否拒绝孤立冲击和不可辨识片段。
static void plateau(float ref, float omega, float ohm, unsigned n, bool impulse)
{
    for (unsigned j=0; j<n; j++) {
        const float current = ref + 0.07f*noise();
        const float w = omega + 2*noise();
        axis_resistance_fb=(axis_resistance_fb_t){
            .observe=true, .iq_ref_a=ref, .omega_e_rad_s=w,
            .current_a={0,current},
            .voltage_q_v=current*ohm+copysignf(0.28f,ref)+motor.flux_wb*w+0.005f*noise(),
        };
        if (impulse && j==30) axis_resistance_fb.current_a.q += 16;
        observe();
    }
}

static void alternate(float ohm, float omega, unsigned ticks)
{
    for (int j=0; j<12; j++) plateau(j%2?9:4,omega,ohm,ticks,false);
}

static void hold_sweep(void)
{
    const float currents[] = {9, -10, 20, -40, 80, -100};
    const float ramps[] = {2, 10, 40};
    unsigned cases=0;
    float latest=0, earliest=0;
    for(unsigned a=0; a<6; a++) for(unsigned b=0; b<3; b++) for(int d=-1; d<=1; d++) {
        const float iq=currents[a], slope=ramps[b];
        axis_resistance_init(&motor);
        axis_protection_init();
        bool tripped=false;
        for(unsigned k=0; k<1000+145000/slope; k++) {
            float rise=fmaxf(0,(float)k-1000)*0.001f*slope;
            float r=motor.nominal_ohm*(1+rise/259.5f);
            float i=iq+.07f*noise();
            float bias=.28f+d*.005f*rise/125;
            if (k>=450 && k<480) bias+=1; // one outlier window
            axis_resistance_fb=(axis_resistance_fb_t){
                .observe=k!=1000+(unsigned)(85000/slope), .iq_ref_a=iq,
                .current_a={0,i},
                .voltage_q_v=i*r+copysignf(bias,iq)+.005f*noise(),
            };
            observe();
            axis_protection_fb=(axis_protection_fb_t){.motor_c=25,.driver_c=35,
                .winding_valid=thermal.valid,
                .winding_c=thermal.winding_c};
            axis_protection_loop();
            if (axis_protection_output.active) {
                assert(axis_protection_output.active==AXIS_FAULT_BIT(AXIS_FAULT_WINDING_TEMP));
                float delta=rise-125;
                assert(delta>-5 && delta<12);
                latest=fmaxf(latest,delta);
                earliest=fminf(earliest,delta);
                tripped=true;
                break;
            }
        }
        assert(tripped);
        ++cases;
    }
    printf("PASS hold ramp %u cases, simulated trip %.2f..%.2f C",cases,150+earliest,150+latest);
    puts("");
    axis_resistance_init(&motor);
    for (int i=0; i<1200; ++i) {
        plateau(10,0,motor.nominal_ohm,100,false);
        if (i>2) {
            assert(thermal.valid);
            assert(fabsf(thermal.winding_c-25)<3);
        }
    }
    puts("PASS hold 120s constant 10 A, cold estimate within 3 C");
    axis_resistance_init(&motor);
    plateau(4,0,.05f,6000,false);
    assert(!axis_resistance_output.valid);
    plateau(20,50,.05f,6000,false);
    assert(!axis_resistance_output.valid);
    plateau(-20,0,.05f,6000,false);
    plateau(-20,0,.065f,550,false);
    assert(thermal.winding_c>100);
    plateau(-30,0,.065f,550,false);
    assert(thermal.winding_c>100);
    assert(axis_resistance_output.relative);
    alternate(.05f,0,66);
    assert(!axis_resistance_output.relative && thermal.valid);
}

int main(void)
{
    // 温度标定和 NTC 不能改变电气估计，维持相同噪声序列。
    axis_resistance_init(&motor);
    plateau(20,0,.05f,300,false);
    plateau(20,0,.06f,300,false);
    const float baseline=axis_resistance_output.raw_ohm;
    axis_resistance_cfg.winding_ref_ohm=.1f;
    axis_resistance_cfg.reference_c=80;
    axis_resistance_cfg.series_ohm=.02f;
    seed=113;
    axis_resistance_init(&motor);
    plateau(20,0,.05f,300,false);
    plateau(20,0,.06f,300,false);
    assert(axis_resistance_output.raw_ohm==baseline);
    axis_resistance_cfg.winding_ref_ohm=axis_resistance_cfg.reference_c=axis_resistance_cfg.series_ohm=0;
    seed=113;
    hold_sweep();
    axis_resistance_init(&motor);
    plateau(10,0,0.05f,5000,false);
    assert(axis_resistance_output.relative && thermal.valid);
    assert(!axis_resistance_output.accepted && fabsf(thermal.winding_c-25)<2);
    axis_resistance_init(&motor);
    for(int k=0;k<18;k++) plateau(k%2?9:4,0,0.05f,58,true);
    assert(!axis_resistance_output.valid);
    for(int k=0;k<18;k++) plateau(k%2?-9:4,0,0.05f,58,false);
    assert(!axis_resistance_output.valid);
    axis_resistance_init(&motor);
    alternate(0.05f,120,80); // 不足一机械圈，仍可用完整电角区间
    assert(axis_resistance_output.valid && fabsf(axis_resistance_output.effective_ohm-.05f)<.00015f);
    axis_resistance_init(&motor);
    alternate(0.05f,628,185);
    assert(axis_resistance_output.valid && fabsf(axis_resistance_output.effective_ohm-.05f)<0.00015f);
    assert(thermal.valid);
    assert(fabsf(thermal.winding_c-(259.5f*.05f/motor.nominal_ohm-234.5f)) < 1);
    float before = axis_resistance_output.effective_ohm;
    alternate(0.075f,628,185);
    float after = axis_resistance_output.effective_ohm;
    assert(thermal.winding_c > 150);
    assert(after > before && after-before<0.00045f);
    printf("PASS observer: constant bias, impulse, polarity, short travel, full turns and slew %g -> %g\n", before, after);

    axis_protection_init();
    assert(axis_protection_cfg.motor_trip_c==150 && axis_protection_cfg.driver_trip_c==100);
    axis_protection_fb=(axis_protection_fb_t){.motor_c=150,.driver_c=99};
    axis_protection_loop();
    assert(axis_protection_output.active==AXIS_FAULT_BIT(AXIS_FAULT_TEMPERATURE));
    axis_protection_fb.motor_c=105.1f;
    axis_protection_fb.driver_c=100;
    axis_protection_loop();
    assert(axis_protection_output.active==AXIS_NTC_TRIP_MASK);
    axis_protection_fb.motor_c=105;
    axis_protection_fb.driver_c=70.1f;
    axis_protection_loop();
    assert(axis_protection_output.active==AXIS_FAULT_BIT(AXIS_FAULT_DRIVER_TEMP));
    axis_protection_fb.motor_c=110;
    axis_protection_fb.driver_c=70;
    axis_protection_loop();
    assert(!axis_protection_output.active);
    puts("PASS independent motor 150/105 and driver 100/70 recovery");
    axis_resistance_fb = (axis_resistance_fb_t){0};
    for (unsigned j=0; j<10000; ++j) observe();
    assert(!axis_resistance_output.valid && !thermal.valid);
    puts("PASS stale winding estimates expire");
    axis_protection_fb = (axis_protection_fb_t){.motor_c=20,.driver_c=25,.winding_c=150};
    axis_protection_loop();
    assert(!axis_protection_output.active);
    axis_protection_fb.winding_valid=true;
    axis_protection_loop();
    assert(axis_protection_output.active==AXIS_FAULT_BIT(AXIS_FAULT_WINDING_TEMP));
    axis_protection_fb.winding_valid=false;
    axis_protection_fb.motor_c=106;
    axis_protection_loop();
    assert(axis_protection_output.active==AXIS_FAULT_BIT(AXIS_FAULT_WINDING_TEMP));
    axis_protection_fb.motor_c=105;
    axis_protection_loop();
    assert(!axis_protection_output.active);
    axis_protection_cfg.recovery_pct=60;
    axis_protection_fb.motor_c=150;
    axis_protection_loop();
    axis_protection_fb.motor_c=91;
    axis_protection_loop();
    assert(axis_protection_output.active==AXIS_FAULT_BIT(AXIS_FAULT_TEMPERATURE));
    axis_protection_fb.motor_c=90;
    axis_protection_loop();
    assert(!axis_protection_output.active);
}
