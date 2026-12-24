#include "axis_offline_ident.h"
#include "axis_timing.h"
#include "axis_resistance.h"
#include "axis_current_loop.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

typedef struct { float r, ld, lq, flux, amp; unsigned pairs; } model_t;
static const model_t models[] = {
    {.018f,18e-6f,24e-6f,.003f,8,8},
    {.0458f,41e-6f,51e-6f,.0056f,8,16},
    {.19f,220e-6f,300e-6f,.014f,4,7},
    {.65f,800e-6f,1100e-6f,.023f,2,4},
};
static unsigned seed = 42;
static float noise(void) {
    seed = seed*1664525u + 1013904223u;
    return (float)(seed >> 8)/8388608 - 1;
}

// Synthetic current-loop response, independent voltage equation and mechanical drag.
static void offline(model_t m, float *peak) {
    const float dt = AXIS_FAST_DT;
    axis_offline_ident_cfg.current_limit_a = m.amp;
    axis_offline_ident_cmd.run = true;
    axis_offline_ident_init();
    float d=0, q=0, w=0;
    axis_offline_ident_output_t *out = &axis_offline_ident_output;
    for (int j=0; j<20000; ++j) {
        const float d0=d, q0=q;
        d += .12f*(out->id-d);
        q += .12f*(out->iq-q);
        w = out->lock_angle ? 0 : w + dt*(3500*q-3*w);
        axis_offline_ident_fb=(axis_offline_ident_fb_t){
            .valid=true, .omega_e_rad_s=w+.12f*noise(),
            .current_a={d+.012f*noise(),q+.012f*noise()},
            .voltage_v={m.r*(d+d0)/2+m.ld*(d-d0)/dt+.08f+.25f*j*dt+.002f*noise(),
                        m.r*(q+q0)/2+m.lq*(q-q0)/dt+w*(m.flux+m.ld*d)+.002f*noise()}
        };
        axis_offline_ident_loop();
        if (out->state!=AXIS_OFFLINE_IDENT_RUNNING) break;
    }
    assert(out->state==AXIS_OFFLINE_IDENT_DONE);
    axis_offline_ident_result_t r=out->result;
    float ratio[]={r.resistance_ohm/m.r,r.ld_h/m.ld,r.lq_h/m.lq,r.flux_wb/m.flux};
    for(int i=0;i<4;++i) peak[i]=fmaxf(peak[i],100*fabsf(ratio[i]-1));
}

static float online(model_t m, float w, int sign, int variant) {
    const float dt=.001f;
    axis_resistance_motor_t motor={dt,m.r,m.ld,m.lq,1.04f*m.flux,m.pairs};
    axis_resistance_init(&motor);
    axis_resistance_cfg.min_current_a=.3f*m.amp;
    axis_resistance_cfg.min_step_a=.4f*m.amp;
    unsigned dwell = fabsf(w)<4 && w!=0 ? 650 : fabsf(w)==8 ? 180 : 100;
    float theta=.31f*variant;
    for(unsigned j=0;j<12*dwell;++j) {
        unsigned step=j/dwell;
        float ref=sign*m.amp*(step%2 ? 1.2f : (variant && step%4 ? .6f : .45f));
        float i=ref+.01f*noise();
        float v=m.r*1.22f*i + w*m.flux + sign*(.16f+.001f*j*dt+.012f*cosf(6*theta)) + .002f*noise();
        theta += w*dt;
        axis_resistance_fb=(axis_resistance_fb_t){
            .observe=true,  .iq_ref_a=ref, .current_a={0,i},
            .voltage_q_v=v,.omega_e_rad_s=w+.08f*noise()
        };
        axis_resistance_loop();
    }
    if(!axis_resistance_output.valid || axis_resistance_output.relative) return -1;
    return 100*fabsf(axis_resistance_output.effective_ohm/(m.r*1.22f)-1);
}

// Exercise the same fast-loop accumulator as the ISR. A single 1 kHz snapshot
// aliases this synchronous ripple into a current-dependent voltage bias.
static void integrated(model_t m, float w, int sign, bool jump) {
    axis_resistance_motor_t motor={.001f,m.r,m.ld,m.lq,1.04f*m.flux,m.pairs};
    axis_resistance_init(&motor);
    axis_resistance_cfg.min_current_a=.3f*m.amp;
    axis_resistance_cfg.min_step_a=.4f*m.amp;
    float last=0;
    for(unsigned j=0;j<12*180;++j) {
        bool high=(j/180)%2;
        float ref=sign*m.amp*(high ? 1.2f : .45f);
        float speed=w+((jump && high) ? 15 : 0);
        axis_resistance_fb_t fb={.observe=true,.iq_ref_a=ref,.omega_e_rad_s=speed};
        for(unsigned k=0;k<AXIS_FAST_HZ/AXIS_SLOW_HZ;k++) {
            float ripple=cosf(k * AXIS_TWO_PI_F / (AXIS_FAST_HZ/AXIS_SLOW_HZ));
            float now=ref + .03f*ripple;
            float id=.1f*ripple;
            float v=m.r*1.22f*(now+last)*.5f + m.lq*(now-last)*AXIS_FAST_HZ +
                speed*(m.flux+m.ld*id) + sign*.16f + ref*.01f*ripple;
            axis_resistance_accumulate(&fb.interval,last,now,v,speed,motor.flux_wb+m.ld*id);
            last=now;
            fb.voltage_q_v=v;
            fb.current_a=(axis_dq_t){id,now};
        }
        axis_resistance_fb=fb;
        axis_resistance_loop();
    }
    if(jump) {
        assert(!axis_resistance_output.accepted && !axis_resistance_output.valid);
    } else {
        assert(axis_resistance_output.valid && !axis_resistance_output.relative);
        assert(fabsf(axis_resistance_output.effective_ohm/(1.22f*m.r)-1)<.003f);
    }
}

// Close the production PI loop around a dq plant with independently perturbed
// parameters. Substep the plant in the rotor frame while the bridge holds alpha/beta.
static void closed_loop(model_t m) {
    axis_current_cfg.resistance_ohm=m.r*.93f;
    axis_current_cfg.ld_h=m.ld*1.1f;
    axis_current_cfg.lq_h=m.lq*.92f;
    axis_current_cfg.flux_wb=m.flux*.96f;
    axis_current_loop_init();
    axis_offline_ident_cfg.current_limit_a=m.amp;
    axis_offline_ident_cmd.run=true;
    axis_offline_ident_init();
    axis_offline_ident_output_t *out=&axis_offline_ident_output;
    float theta=0,w=0,d=0,q=0;
    for(int j=0;j<20000;++j) {
        float a=d*cosf(theta)-q*sinf(theta), b=d*sinf(theta)+q*cosf(theta);
        axis_current_fb=(axis_current_fb_t){.vbus_v=48,
            .current={a,-.5f*a+.8660254f*b,-.5f*a-.8660254f*b}};
        if(!out->lock_angle) {
            axis_current_fb.theta_e=(uint16_t)lroundf(theta*65536/AXIS_TWO_PI_F);
            axis_current_fb.omega_e_rad_s=w;
        }
        axis_current_observe();
        axis_offline_ident_fb=(axis_offline_ident_fb_t){
            .current_a=axis_current_measured_a,.voltage_v=axis_current_voltage_v,
            .omega_e_rad_s=w,.valid=true
        };
        axis_offline_ident_loop();
        if(out->state!=AXIS_OFFLINE_IDENT_RUNNING) break;
        axis_current_cmd=(axis_current_cmd_t){out->id,out->iq};
        axis_current_loop();
        axis_pwm_duty_t p=axis_current_output;
        float u=16*(2*p.duty_a-p.duty_b-p.duty_c);
        float v=48*(p.duty_b-p.duty_c)*AXIS_INV_SQRT3_F;
        const float h=AXIS_FAST_DT/16;
        for(int k=0;k<16;k++) {
            float ud=u*cosf(theta)+v*sinf(theta);
            float uq=v*cosf(theta)-u*sinf(theta);
            float dd=(ud-m.r*d+w*m.lq*q)/m.ld;
            float dq=(uq-m.r*q-w*(m.ld*d+m.flux))/m.lq;
            d+=h*dd;
            q+=h*dq;
            w+=h*(3500*q-3*w);
            theta+=h*w;
        }
    }
    axis_offline_ident_result_t r=out->result;
    printf("PI plant %.1f mOhm, status %d: error %% %.3f %.3f %.3f %.3f\n",
        m.r*1000,out->error,100*(r.resistance_ohm/m.r-1),100*(r.ld_h/m.ld-1),
        100*(r.lq_h/m.lq-1),100*(r.flux_wb/m.flux-1));
    assert(out->state==AXIS_OFFLINE_IDENT_DONE);
    assert(fabsf(r.resistance_ohm/m.r-1)<.02f && fabsf(r.ld_h/m.ld-1)<.04f);
    assert(fabsf(r.lq_h/m.lq-1)<.08f && fabsf(r.flux_wb/m.flux-1)<.03f);
}

int main(void) {
    float peak[4]={0};
    const float speeds[]={0,2,8,30,120,400,800};
    for(unsigned m=0;m<4;m++) for(int repeat=0;repeat<12;repeat++) offline(models[m],peak);
    printf("48 offline peak errors (%%) Rs %.4f Ld %.4f Lq %.4f flux %.4f\n",peak[0],peak[1],peak[2],peak[3]);
    seed=42;  // Independent of offline stage duration.
    unsigned total=0;
    float worst=0;
    for(unsigned k=0;k<7;k++) {
        float max=0;
        unsigned count=0;
        for(unsigned m=0;m<4;m++) for(int sign=-1;sign<=1;sign+=2)
            for(int v=0;v<2;v++) {
                float error=online(models[m],sign*speeds[k],sign,v);
                if(error>=0) ++count;
                max=fmaxf(max,error);
            }
        printf("electrical %g rad/s: %u/16 peak %.4f%%\n",speeds[k],count,max);
        worst=fmaxf(worst,max);
        total+=count;
    }
    for(unsigned m=0;m<4;m++) for(int sign=-1;sign<=1;sign+=2) {
        integrated(models[m],sign*8,sign,false);
        integrated(models[m],sign*800,sign,false);
        integrated(models[m],sign*30,sign,true);
    }
    puts("PASS fast-loop synchronous ripple rejection and speed mismatch rejection");
    for(unsigned m=0;m<4;m++) closed_loop(models[m]);
    fflush(stdout);
    assert(total==112 && worst<2);
    for(int i=0;i<4;i++) assert(peak[i]<2);
}
