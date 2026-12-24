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
int main(void)
{
    assert(drag_s(0)==0 && drag_s(.5f)==.5f && drag_s(1)==1);
    for(unsigned i=1;i<=2000;i++)assert(drag_s(i/2000.f)>=drag_s((i-1)/2000.f));
    uint32_t v;
    assert(gd_sweep_read(0x262a,&v) && v==0x49444433);
    assert(gd_sweep_read(0x2622,&v) && v==50000);
    assert(!gd_sweep_write(0x2622,50001));
    assert(!gd_sweep_write(0x2620,50001));
    assert(gd_sweep_write(0x2620,50000));
    assert(gd_sweep_write(0x2620,7000) && gd_sweep_write(0x2621,2000));
    assert(gd_sweep_write(0x2623,10000));
    assert(!gd_sweep_write(0x2624,0x41524d31));
    assert(gd_sweep_write(0x2624,ARM_KEY));
    assert(!gd_sweep_write(0x2624,0x46574431));
    assert(!gd_sweep_write(0x2624,0x52455631));
    assert(gd_sweep_write(0x2624,START_KEY) && gd_sweep_begin());
    assert(!gd_sweep_over(49.999f,49.999f,0));
    assert(gd_sweep_over(50.f,0,50.f) && trip_rebuilt_ma==50000);
    axis_current_loop_init();
    axis_current_fb.vbus_v=33.6f;
    // Balanced RL model with one queued PWM interval, no rotor or encoder feedback.
    float i[3]={0},u[3]={0},maxerr=0;
    float R=.110f,L=.000135f,decay=expf(-R*AXIS_FAST_DT/L);
    int angle=0;
    for(unsigned k=0;k<109000;++k){
        gd_sweep_clock(k);
        if(k%200==0) assert(gd_sweep_write(0x2624,0x50494e47));
        axis_current_fb.current=(axis_phase_current_t){i[0],i[1],i[2]};
        unsigned last=phase;
        assert(gd_sweep_next());
        angle+=(int16_t)(phase-last);
        assert(axis_current_cmd.iq==0 && axis_current_cmd.id<=7.001f);
        if(k>=5000 && k<105000) {
            assert(fabsf(axis_current_cmd.id-7)<.001f);
            maxerr=fmaxf(maxerr,hypotf(axis_current_measured_a.d-7,axis_current_measured_a.q));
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
    assert(!gd_sweep_next() && state==DONE && rows==128 && maxerr<.1f);
    assert(abs(angle-1336934)<100 && axis_current_cmd.id==0);
    assert(!gd_sweep_write(0x2624,ARM_KEY));
    printf("PASS drag RL peak dq tracking error %.5f A, %d angle counts, %u rows\n",maxerr,angle,rows);
    state=ACTIVE;
    gd_sweep_clock(heartbeat+LEASE);
    assert(state==EXPIRED && !gd_sweep_next());
    state=ACTIVE;
    assert(gd_sweep_write(0x2624,0) && !gd_sweep_next());
    state=ACTIVE;wave=(sweep_t){0};bad_ticks=0;
    axis_current_loop_init();
    axis_current_fb.current=(axis_phase_current_t){-5,2.5f,2.5f};
    for(unsigned k=0;k<199;k++){
        assert(gd_sweep_next());
        assert(axis_current_voltage_v.d>1.f && axis_current_voltage_v.d<=33.6f*.9f*AXIS_INV_SQRT3_F+.001f);
    }
    assert(!gd_sweep_next() && state==FAILED);
    puts("PASS drag stop, expiry, tracking loss, 50 A threshold and single run");
}
