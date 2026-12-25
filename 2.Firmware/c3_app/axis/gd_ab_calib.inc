// GD production joint: matched forward and reverse scans, no sensor programming.
#include "axis_encoder_calib.h"
#include "axis_trace.h"
#include <math.h>
#include <string.h>

axis_encoder_calib_cmd_t axis_encoder_calib_cmd;
axis_encoder_calib_fb_t axis_encoder_calib_fb;
axis_encoder_calib_output_t axis_encoder_calib_output;
axis_trace_t cal_trace;
_Atomic unsigned cal_points[CAL_SAMPLES];
enum { RAMP=2000, LOCK=3000, ACC=50000, CRUISE=24000,
       BEGIN=LOCK+ACC, TRAIN=BEGIN+3000, FIT=TRAIN+10000,
       TEST=FIT+1000, DOWN=BEGIN+CRUISE, LEG=DOWN+ACC-LOCK, REVERSE=LOCK+LEG+2000, END=REVERSE+LEG+RAMP };
_Static_assert(AXIS_FAST_HZ==10000 && AXIS_ENCODER_POINTS==128,"GD scan timing");
static struct {
    unsigned t,phase,points;
    uint16_t a,b,last_a,last_b,zero_a,zero_b;
    int sa,sb,za,zb;
    int sum[128];
    uint16_t n[128];
    int32_t forward_c;
    unsigned first_phase;
    uint16_t forward_zero;
    unsigned peak[4]; // forward-only on +/- then double-sided on +/-

    int32_t c_travel;
    uint16_t last_c;

} r;
// At constant speed ten turns revisit the same phase within one raw count.
// Save phase-wise extrema, sufficient for monotone inverse tables, instead
// of allocating 10,000 samples in SRAM. Keep a separate first turn for UI.
static int16_t lo[1000], hi[1000], preview[256];
static axis_encoder_table_t positive;
volatile unsigned gd_ab_stats[8];
unsigned axis_encoder_calib_duration_ms(const axis_encoder_calib_cfg_t *c){
    return gd_scan_poles_valid(c->pole_pairs) && c->align_current_a>0 && c->align_current_a<=10 ? END/10+100 : 0;
}
unsigned axis_encoder_calib_timeout_ms(void){return axis_encoder_calib_duration_ms(&axis_encoder_calib_cfg);}
bool axis_encoder_calib_valid(const axis_encoder_calib_cfg_t *c){
    return c->period_s==AXIS_FAST_DT && c->kind==1 && axis_encoder_calib_duration_ms(c);
}
void axis_encoder_calib_init(void){
    // The target libc clears one byte per iteration. Keep the first ISR bounded.
    r.t=r.phase=r.points=0;
    r.forward_c=0;
    for(unsigned i=0;i<4;i++)r.peak[i]=0;
    r.sa=r.sb=r.za=r.zb=r.c_travel=0;
    axis_encoder_calib_output_t *o=&axis_encoder_calib_output;
    o->state=0;o->error=0;o->theta_e=0;
    o->omega_e_rad_s=o->id=o->iq=0;
    o->result.sin2_counts=o->result.cos2_counts=0;
    o->result.table.length=0;
    o->result.table.c_reverse=0;
    for(unsigned i=0;i<4;i++)o->result.table.pair_q6[i]=0;
    // All other fields are assigned before the result can be published.
}
static void abort_scan(unsigned reason){
    axis_encoder_calib_output.state=AXIS_ENCODER_CALIB_FAILED;
    axis_encoder_calib_output.error=reason;
    trace_publish(&cal_trace,r.points,0x15,reason);
}
static int delta(int x,int y){return (int16_t)(x-y);}
static unsigned mag(int d){return d<0?(unsigned)-d:(unsigned)d;}
static float smooth(float x){
    float y=x>.5f?1.f-x:x;
    float v=y*y*y*(10.f+y*(6.f*y-15.f));
    return x>.5f?1.f-v:v;
}
static void compare(const axis_encoder_table_t *lut, unsigned direction, int err, unsigned ref){
    uint16_t sample=lut->origin+ref+err;
    unsigned old=mag(delta(axis_encoder_table_correct(&positive,sample),r.forward_zero+ref));
    unsigned both=mag(delta(axis_encoder_table_correct(lut,sample),
                             axis_encoder_calib_output.result.electrical_zero+ref));
    if(old>r.peak[direction])r.peak[direction]=old;
    if(both>r.peak[direction+2])r.peak[direction+2]=both;
}
void axis_encoder_calib_loop(void){
    axis_encoder_calib_output_t *o=&axis_encoder_calib_output;
    axis_encoder_calib_result_t *res=&o->result;
    axis_encoder_table_t *lut=&res->table;
    const axis_encoder_calib_fb_t *f=&axis_encoder_calib_fb;
    if(!axis_encoder_calib_cmd.run){axis_encoder_calib_init();return;}
    if(o->state>=AXIS_ENCODER_CALIB_DONE)return;
    o->state=AXIS_ENCODER_CALIB_RUNNING;
    const unsigned poles=axis_encoder_calib_cfg.pole_pairs;
    unsigned t=r.t++;
    bool rev=t>=REVERSE;
    unsigned s=rev?t-REVERSE+LOCK:t;
    if(t<8)gd_ab_stats[t]=0;
    if(t<128 || (rev && s<LOCK+128)){
        unsigned i=rev?s-LOCK:t;
        r.sum[i]=0;r.n[i]=0;
    }
    if(t==REVERSE-1){
        r.forward_c=r.c_travel;r.c_travel=0;
        float expected=74.f*65536.f*axis_encoder_cfg.pri_teeth/(axis_encoder_cfg.gear_ratio*axis_encoder_cfg.sec_teeth);
        // After the forward fit the trace holds 128 forward-table entries.
        if(!r.sa || r.points!=128 || fabsf(mag(r.forward_c)-expected)>.08f*expected){
            abort_scan(AXIS_CALIB_TRAVEL_ERROR);return;
        }
    }

    uint16_t a=f->pair.a,b=f->pair.b;
    if(f->pair.fresh!=3 || !f->sec_valid ||
       (t && (mag(delta(a,r.last_a))>512 || mag(delta(b,r.last_b))>512))){
        abort_scan(AXIS_CALIB_BAD_FRAME);return;
    }
    if(t>LOCK)r.c_travel+=delta(f->sec_raw,r.last_c);
    r.last_c=f->sec_raw;r.last_a=a;r.last_b=b;
    if(t==LOCK-500){r.a=a;r.b=b;}
    if(t>=LOCK-500 && t<LOCK){
        r.za+=delta(a,r.a);r.zb+=delta(b,r.b);
        if(t==LOCK-1){r.zero_a=r.a+r.za/500;r.zero_b=r.b+r.zb/500;}
    }
    // phase is a Q32 mechanical turn. Feedback corresponds to the previous command.
    unsigned ref=r.phase>>16;
    if(t>=LOCK && !r.sa && ref>=8192){
        r.sa=delta(a,r.zero_a)>0?1:-1;r.sb=delta(b,r.zero_b)>0?1:-1;
        res->pri_reverse=r.sa<0;
        lut->reverse_b=r.sb<0;
        lut->b_offset=(uint16_t)(r.sa*r.zero_a-r.sb*r.zero_b);
        lut->origin=(uint16_t)(r.sa*r.zero_a);
    }
    if(r.sa){
        uint16_t u=r.sa*a,v=r.sb*b+lut->b_offset;
        int gap=delta(v,u);
        uint16_t fused=u+gap/2;
        int err=delta(fused,lut->origin+ref);
        if(mag(gap)>AXIS_ENCODER_FUSION_GAP_LIMIT || mag(err)>1456 || mag(err)*poles>14563u){abort_scan(AXIS_CALIB_TRAVEL_ERROR);return;}
        if(s>=TRAIN && s<FIT){
            unsigned bin=((uint16_t)(fused-lut->origin+256))>>9;
            r.sum[bin]+=err;r.n[bin]++;
        }
        if(s>=FIT && s<FIT+128){
            unsigned i=s-FIT;
            if(r.n[i]<30){abort_scan(AXIS_CALIB_FIT_ERROR);return;}
            int q=r.sum[i]*64/r.n[i];
            int reverse_q=q;
            if(mag(q)>AXIS_ENCODER_FIT_LIMIT_Q6 || mag(q)*poles>AXIS_ENCODER_FIT_LIMIT_ELEC_Q6){abort_scan(AXIS_CALIB_FIT_ERROR);return;}
            if(rev)q=(q+positive.error_q6[i])/2;
            if((i && q-lut->error_q6[i-1]>=32768) ||
               (i==127 && lut->error_q6[0]-q>=32768)){
                abort_scan(AXIS_CALIB_FIT_ERROR);return;
            }
            lut->error_q6[i]=q;
            if(rev){
                // Trace layout: 0..127 forward table, 128..255 reverse table,
                // 256..383 fused table. Publish both reverse and fused only
                // after all 128 fused bins have passed their checks.
                atomic_store(&cal_points[128+i],(uint16_t)reverse_q);
                atomic_store(&cal_points[256+i],(uint16_t)q);
                if(i==127)r.points=384;
            }else{
                positive.error_q6[i]=q;
                atomic_store(&cal_points[i],(uint16_t)q);
                r.points=i+1;
            }
            if(i==127){
                lut->length=128;
                res->electrical_zero=axis_encoder_table_correct(lut,lut->origin);
                if(!rev){
                    positive.origin=lut->origin;positive.length=128;
                    r.forward_zero=res->electrical_zero;
                }
            }
        }
        if(s>=TEST && s<DOWN){
            unsigned k=s-TEST,i=k%1000;
            if(!rev){
                if(!k)r.first_phase=r.phase;
                if(k<1000 || err<lo[i])lo[i]=err;
                if(k<1000 || err>hi[i])hi[i]=err;
                if(k<1000 && (!k || k*256u/1000!=(k-1)*256u/1000))
                    preview[k*256u/1000]=err;
            }else{
                compare(lut,1,err,ref);
                if(k<2000){
                    unsigned phase=(r.first_phase+(uint32_t)(4294967.296f+.5f)*i)>>16;
                    compare(lut,0,k<1000?lo[i]:hi[i],phase);
                }
                if(k<256){
                    unsigned j=(k*1000+255)/256;
                    unsigned phase=(r.first_phase+(uint32_t)(4294967.296f+.5f)*j)>>16;
                    unsigned v=delta(axis_encoder_table_correct(lut,lut->origin+phase+preview[k]),
                                     res->electrical_zero+phase);
                    atomic_store(&cal_points[384+k],(uint16_t)v);
                    r.points=384+k+1;
                }
            }
        }
    }
    float speed=0;
    if(s>=LOCK && s<DOWN+ACC){
        unsigned k=s<BEGIN?s-LOCK+1:s<DOWN?ACC:DOWN+ACC-s;
        speed=smooth(k*(1.f/ACC));
        uint32_t step=(uint32_t)(4294967.296f*speed+.5f);
        r.phase+=rev?0u-step:step;
        if(rev)speed=-speed;
    }
    o->theta_e=(uint16_t)((r.phase*poles)>>16);
    o->omega_e_rad_s=speed*(AXIS_TWO_PI_F*GD_SCAN_RPS)*poles;
    o->id=axis_encoder_calib_cfg.align_current_a*smooth(t<RAMP?t/(float)RAMP:t>=END-RAMP?(END-t-1)/(float)RAMP:1.f);
    // Persist both validation peaks even if braking later trips a fault.
    if(t==REVERSE+DOWN-LOCK-1)
        for(unsigned i=0;i<4;i++)gd_ab_stats[i]=r.peak[i];
    if(t+1==END){
        for(unsigned i=0;i<4;i++)gd_ab_stats[i]=r.peak[i];
        gd_ab_stats[4]=r.forward_c;gd_ab_stats[5]=r.c_travel;
        gd_ab_stats[6]=r.forward_zero;gd_ab_stats[7]=res->electrical_zero;
        float travel=74.f*65536.f*axis_encoder_cfg.pri_teeth/(axis_encoder_cfg.gear_ratio*axis_encoder_cfg.sec_teeth);
        if((axis_encoder_cfg.table.length==128 && axis_encoder_cfg.table.c_reverse!=(r.forward_c<0)) || r.points!=640 || (r.forward_c<0)==(r.c_travel<0) ||
           fabsf(mag(r.c_travel)-travel)>.08f*travel){
            abort_scan(AXIS_CALIB_TRAVEL_ERROR);return;
        }
        unsigned before=r.peak[0]>r.peak[1]?r.peak[0]:r.peak[1];
        unsigned after=r.peak[2]>r.peak[3]?r.peak[2]:r.peak[3];
        if(after>AXIS_ENCODER_FIT_LIMIT_Q6/64 || after*poles>AXIS_ENCODER_FIT_LIMIT_ELEC_Q6/64 || after>before+5){abort_scan(AXIS_CALIB_FIT_ERROR);return;}
        lut->c_reverse=r.forward_c<0;
        o->state=AXIS_ENCODER_CALIB_DONE;
    }
    unsigned stage=t<RAMP?0:t<LOCK?1:t<DOWN?2:t<REVERSE?3:s<DOWN?4:5;
    trace_publish(&cal_trace,r.points,16+stage,0);
}
