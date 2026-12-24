#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include "gd_sweep.c"

static bool off(void){return false;}
const axis_ops_t axis_ops={.read_pwm_state=off};
bool sys_idle_confirmed(void){return true;}
bool sys_request(sys_action_t a){return a==SYS_SWEEP || a==SYS_DISABLE;}
unsigned sys_update_state(void){return UPDATE_IDLE;}
#ifdef _WIN32
#include <io.h>
#include <fcntl.h>
#endif
static unsigned seed=1;
static double noise(void) {
    seed=1664525*seed+1013904223;
    return ((double)(seed>>8)/8388608-1);
}
int main(int argc,char **argv){
    if(argc!=11 && argc!=13) return 2;
    if(argc==13) seed=(unsigned)atoi(argv[11]);
    unsigned lock_tick=argc==13 ? (unsigned)atoi(argv[12]) : 0;
    double R=atof(argv[1]),Ld=atof(argv[2]),Lq=atof(argv[3]),pm=atof(argv[4]);
    int pp=atoi(argv[5]);
    double J=atof(argv[6]),load=atof(argv[7]),drop=atof(argv[8]),theta=atof(argv[9]);
    double sigma=atof(argv[10]);

    axis_current_fb.vbus_v=33;
    assert(gd_sweep_write(0x2624,ARM_KEY)&&gd_sweep_write(0x2624,START_KEY)&&gd_sweep_begin());
    double initial=theta,excursion=0;
    double d=0,q=0,wm=0,ua=0,ub=0,peak=0;
    for(unsigned k=0;k<total;k++){
        gd_sweep_clock(k);
        if(k%200==0) assert(gd_sweep_write(0x2624,0x50494e47));
        double a=d*cos(theta)-q*sin(theta)+sigma*noise();
        double b=d*sin(theta)+q*cos(theta)+sigma*noise();
        double c=-.5*a+.8660254*b;
        axis_current_fb.current=(axis_phase_current_t){a,c,-a-c};
        double amps=fmax(fabs(a),fmax(fabs(c),fabs(-a-c)));
        peak=fmax(peak,amps);
        if(gd_sweep_over(amps,amps,amps)||!gd_sweep_next()){
            fprintf(stderr,"stop tick %u peak %.3f",k,peak);
            return 3;
        }
        for(int j=0;j<8;j++){
            double dt=.0001/8, cs=cos(theta),sn=sin(theta),we=wm*pp;
            double loss=drop/fmax(.2,hypot(d,q));
            double dd=(ua*cs+ub*sn-(R+loss)*d+we*Lq*q)/Ld;
            double dq=(ub*cs-ua*sn-(R+loss)*q-we*(pm+Ld*d))/Lq;
            double torque=1.5*pp*(pm+(Ld-Lq)*d)*q;
            wm+=dt*(torque-.003*wm-load*tanh(wm/.05))/J;
            // Host-only sudden lock, independent of the estimator.
            if(lock_tick && k>=lock_tick) wm=0;
            theta+=dt*we;
            excursion=fmax(excursion,fabs(theta-initial));
            d+=dt*dd; q+=dt*dq;
        }
        axis_pwm_duty_t p=axis_current_output;
        ua=11*(2*p.duty_a-p.duty_b-p.duty_c);
        ub=33*(p.duty_b-p.duty_c)*AXIS_INV_SQRT3_F;
    }
    assert(!gd_sweep_next()&&state==DONE);
#ifdef _WIN32
    _setmode(_fileno(stdout),_O_BINARY);
#endif
    fprintf(stderr,"peak %.3f rotor_peak_deg %.3f rotor_end_deg %.3f",peak,excursion*57.29578/pp,(theta-initial)*57.29578/pp);
    fwrite((const void*)gd_vbins,sizeof gd_vbins,1,stdout);
    fwrite((const void*)gd_flux_bins,sizeof gd_flux_bins,1,stdout);
    fwrite((const void*)&gd_flux_complete,4,1,stdout);
    return 0;
}
