// Host only. No CAN, flash, or gate commands. Fixed RL sensitivity sweep.
#include "gd_wave.h"
#include "kth_hold.h"
#include "axis_current_loop.h"
#include <assert.h>
#include <stdio.h>
static void simulate(float L,float bandwidth)
{
    axis_current_cfg.id_bw_hz=axis_current_cfg.iq_bw_hz=bandwidth;
    axis_current_loop_init();
    axis_current_fb.vbus_v=33.f;
    float a=expf(-.11f*AXIS_FAST_DT/L), i=0, v=0, peak=0, ss=0;
    for (unsigned n=0;n<30000;n++) {
        float ref=60*drag_s((n<15000?n:29999-n)*.0001f);
        float measured=i+1.0f*sinf(6.2831853f*.213f*n);
        if(fabsf(measured)>=80.f) {
            printf("L=%.0f uH BW=%.0f Hz trip at %.4fs ref=%.2f measured=%.2f A\n",L*1e6f,bandwidth,n*.0001f,ref,measured);
            return;
        }
        peak=fmaxf(peak,fabsf(i));
        if(n>=10000 && n<20000) ss+=(i-60)*(i-60);
        axis_current_fb.current=(axis_phase_current_t){measured,-measured/2,-measured/2};
        axis_current_cmd=(axis_current_cmd_t){ref,0};
        axis_current_loop();
        i=a*i+(1-a)*v/.11f;
        v=axis_current_voltage_v.d;
    }
    printf("L=%.0f uH BW=%.0f Hz peak=%.2f A hold RMSE=%.2f A\n",L*1e6f,bandwidth,peak,sqrtf(ss/10000));
}
int main(void){
    kth_hold_t h={0};
    kth_sample_t s={0};
    s.channel[0].status=KTH_DISABLED;
    for(unsigned n=0;n<50000;n++) {
        s.channel[1].status=n%10000==0?KTH_CRC:KTH_OK;
        s.channel[2].status=n%2==0?KTH_HEADER:KTH_OK;
        kth_hold_tick(&h,&s,true);
        assert(h.count==(n+1)/10000);
    }
    for(unsigned k=0;k<5;k++) {
        assert(!h.packed[k][0] && h.packed[k][1]==(1u<<16)+10000 && h.packed[k][2]==5000);
    }
    h=(kth_hold_t){0};
    for(unsigned n=0;n<9999;n++) kth_hold_tick(&h,&s,true);
    kth_hold_tick(&h,&s,false); kth_hold_tick(&h,&s,true);
    assert(!h.count && h.ended);
    puts("PASS hold windows, injected CRC/header, interrupted run");
    for(unsigned n=0;n<3;n++){
        float bw=n==2?200:(n?250:500);
        simulate(135e-6f,bw);simulate(42e-6f,bw);simulate(35e-6f,bw);simulate(30e-6f,bw);
    }
}
