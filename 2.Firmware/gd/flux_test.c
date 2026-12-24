#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include "gd_sweep.c"

static bool off(void){return false;}
const axis_ops_t axis_ops={.read_pwm_state=off};
bool sys_idle_confirmed(void){return true;}
bool sys_request(sys_action_t a){return a==SYS_SWEEP || a==SYS_DISABLE;}
unsigned sys_update_state(void){return UPDATE_IDLE;}
int main(int argc,char **argv) {
    int mode=argc>1 ? argv[1][0] : 0;
    uint32_t value;
    assert(gd_sweep_read(0x262a,&value) && value==0x464c5035);
    assert(gd_sweep_read(0x2623,&value) && value==5800);
    assert(!gd_sweep_write(0x2624,0x464c4134));
    assert(!gd_sweep_write(0x2624,0x56494131));
    assert(!gd_sweep_write(0x2624,START_KEY));
    assert(gd_sweep_write(0x2624,ARM_KEY) && gd_sweep_write(0x2624,START_KEY) && gd_sweep_begin());
    assert(profile.trip==10 && total==58000);
    axis_current_fb.vbus_v=33;
    for(unsigned k=0;k<total;k++) {
        gd_sweep_clock(k);
        if(k%200==0 && (mode!='h'|| k<13000)) assert(gd_sweep_write(0x2624,0x50494e47));
        axis_sincos_t sc=axis_sincos(phase);
        float a=4*sc.cos+sc.sin,b=4*sc.sin-sc.cos;
        if(mode=='s' || (mode=='c' && k>=22500)) a=b=0;
        axis_current_fb.current=(axis_phase_current_t){a,-.5f*a+.8660254f*b,-.5f*a-.8660254f*b};
        if(!gd_sweep_next()) {
            assert((mode=='h' && state==EXPIRED) || ((mode=='s'||mode=='c') && state==FAILED));
            if(mode=='s') assert(k==20999);
            assert(!gd_flux_complete);
            return 0;
        }
        axis_pwm_duty_t p=axis_current_output;
        float v=hypotf(11*(2*p.duty_a-p.duty_b-p.duty_c),33*(p.duty_b-p.duty_c)*AXIS_INV_SQRT3_F);
        assert(v<1.051f);
        if((k>=15000 && k<30500) || (k>=50000 && k<54000)) assert(fabsf(v-1.05f)<.001f);
        if(k>=37000 && k<41000) assert(fabsf(v-1.f)<.001f);
        if(k>=43500 && k<47500) assert(fabsf(v-.95f)<.001f);
        if(k==total-1) assert(v<.001f);
    }
    assert(!mode && !gd_sweep_next() && state==DONE && !gd_sweep_write(0x2624,ARM_KEY));
    for(int n=0;n<16;n++){
        assert(gd_flux_bins[n].n==(n<4?2000:1000));
        assert(gd_flux_bins[n].energy>16*gd_flux_bins[n].n);
    }
    assert(gd_flux_complete==0x54046401 && gd_sweep_over(10,10,10));
    puts("PASS flux trajectory, no encoder, trip and no replay");
}

