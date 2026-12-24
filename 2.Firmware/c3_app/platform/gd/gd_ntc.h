#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>

#ifndef GD_MOTOR_R25
#define GD_MOTOR_R25 10000
#endif


// Only positive finite divider ratios 16/4079 .. 4079/16. Normalize the
// IEEE binary32 mantissa around 1, then log(m)=2*atanh((m-1)/(m+1)).
// |x| <= 0.172, so the omitted log tail is below 3.1e-8.
static inline float gd_ntc_temp(unsigned raw,float beta,float log_pull_ratio)
{
    if (raw<16 || raw>4079) return NAN;
    float m=(float)raw/(4095u-raw);
    uint32_t bits;
    memcpy(&bits,&m,sizeof bits);
    int e=(int)(bits>>23)-127;
    bits=(bits&0x7fffffu)|0x3f800000u;
    memcpy(&m,&bits,sizeof m);
    if (m>1.41421356f) { m*=.5f; ++e; }
    float x=(m-1)/(m+1), t=x*x;
    float log_ratio=e*0.69314718f+2*x*(1+t*(1.f/3+t*(1.f/5+t*(1.f/7+t/9))));
    return 1.f/(1.f/298.15f+(log_ratio+log_pull_ratio)/beta)-273.15f;
}

static inline float gd_driver_temp(unsigned raw) { return gd_ntc_temp(raw,3900.f,0); }
static inline float gd_motor_temp(unsigned raw,unsigned r25)
{
    // R21 10k to 3.3 V, H11/H12 NTC to ground, B3950.
    if (r25!=10000 && r25!=100000) return NAN;
    return gd_ntc_temp(raw,3950.f,r25==10000?0.f:-2.302585093f);
}
