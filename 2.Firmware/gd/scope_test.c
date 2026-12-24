// Only the device and system boundary is mocked. Run the actual sweep and current PI.
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include "gd_sweep.c"
axis_encoder_fb_t axis_encoder_fb;
static bool off(void){return false;}
const axis_ops_t axis_ops={.read_pwm_state=off};
bool sys_idle_confirmed(void){return true;}
bool sys_request(sys_action_t a){return a==SYS_SWEEP || a==SYS_DISABLE;}
unsigned sys_update_state(void){return UPDATE_IDLE;}
int main(int argc,char**argv){
    assert(argc==2);
    unsigned ma=atoi(argv[1]);
    assert(!gd_sweep_write(0x2620,1000));
    assert(gd_sweep_write(0x2620,ma));
    assert(!gd_sweep_write(0x2624,0x49444131));
    assert(gd_sweep_write(0x2624,ARM_KEY));
    assert(gd_sweep_write(0x2624,START_KEY) && gd_sweep_begin());
    assert(profile.trip==(ma==40000?50:10));
    assert(total==(ma==1?94:5000));
    axis_current_loop_init();
    axis_current_fb.vbus_v=33.6f;
    // Balanced RL model with one queued PWM interval, no rotor or encoder feedback.
    float i[3]={0},u[3]={0},maxerr=0;
    float R=.110f,L=.000135f,decay=expf(-R*AXIS_FAST_DT/L);
    int angle=0;
    for(unsigned k=0;k<total;++k){
        gd_sweep_clock(k);
        if(k%200==0) assert(gd_sweep_write(0x2624,0x50494e47));
        axis_current_fb.current=(axis_phase_current_t){i[0],i[1],i[2]};
        unsigned last=phase;
        assert(gd_sweep_next());
        angle+=(int16_t)(phase-last);
        assert(axis_current_cmd.iq==0 && axis_current_cmd.id<=40.001f);
        if(k>=2000 && k<3000) {
            assert(fabsf(axis_current_cmd.id-ma*.001f)<.001f);
            maxerr=fmaxf(maxerr,hypotf(axis_current_measured_a.d-ma*.001f,axis_current_measured_a.q));
        }
        assert(hypotf(axis_current_voltage_v.d,axis_current_voltage_v.q)<=33.6f*.9f*AXIS_INV_SQRT3_F+.001f);
        axis_pwm_duty_t p=axis_current_output;
        float duty[]={p.duty_a,p.duty_b,p.duty_c};
        float avg=(duty[0]+duty[1]+duty[2])/3;
        for(int n=0;n<3;n++){
            i[n]=decay*i[n]+(1-decay)*u[n]/R;
            u[n]=(duty[n]-avg)*axis_current_fb.vbus_v;
        }
    }
    assert(angle==0 && maxerr<.1f && !gd_sweep_next() && state==DONE);
    assert(!gd_sweep_write(0x2624,ARM_KEY));
    printf("PASS mode=%u ticks=%u peak error=%.5f A\\n",ma,total,maxerr);
}
