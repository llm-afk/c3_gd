#include <assert.h>
#include <stdio.h>
#include "gd_sweep.c"
axis_encoder_fb_t axis_encoder_fb;
static bool off(void){return false;}
const axis_ops_t axis_ops={.read_pwm_state=off};
bool sys_idle_confirmed(void){return true;}
bool sys_request(sys_action_t a){return a==SYS_SWEEP || a==SYS_DISABLE;}
unsigned sys_update_state(void){return UPDATE_IDLE;}
int main(void) {
    assert(!gd_sweep_write(0x2620,500));
    assert(!gd_sweep_write(0x2624,START_KEY));
    assert(gd_sweep_write(0x2624,ARM_KEY) && gd_sweep_write(0x2624,START_KEY) && gd_sweep_begin());
    assert(profile.trip==10 && total==10000);
    axis_current_fb.vbus_v=33;
    float d=0,q=0,u=0,v=0,peak=0;
    for(unsigned k=0;k<10000;k++) {
        gd_sweep_clock(k);
        if(k%200==0) assert(gd_sweep_write(0x2624,0x50494e47));
        axis_current_fb.current=(axis_phase_current_t){d,-.5f*d+.8660254f*q,-.5f*d-.8660254f*q};
        assert(!gd_sweep_over(hypotf(d,q),fabsf(d),fabsf(d)));
        assert(gd_sweep_next());
        axis_pwm_duty_t p=axis_current_output;
        d+= (1-expf(-.11f*.0001f/.00015f))*(u/.11f-d);
        q+= (1-expf(-.11f*.0001f/.00018f))*(v/.11f-q);
        u=11*(2*p.duty_a-p.duty_b-p.duty_c);
        v=33*(p.duty_b-p.duty_c)*AXIS_INV_SQRT3_F;
        peak=fmaxf(peak,hypotf(u,v));
        assert(peak<1.001f);
    }
    assert(!gd_sweep_next() && state==DONE && !gd_sweep_write(0x2624,ARM_KEY));
    for(int n=0;n<84;n++) assert(gd_vbins[n].count==(n<4?300:35));
    assert(!probe_step(0,0,axis_current_fb.current,&(record_t){0}));
    assert(gd_sweep_over(10,10,10));
    fprintf(stderr,"PASS 10000 ticks, %.3f V, fixed profile, trip and no replay\n",peak);
    return fwrite((const void*)gd_vbins,sizeof gd_vbins,1,stdout)!=1;
}
