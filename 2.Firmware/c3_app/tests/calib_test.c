#include "axis_encoder_calib.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <assert.h>
static void test_pair(int sign, unsigned turns, int stuck, int inject)
{
    axis_encoder_calib_cfg.pair_turns = turns;
    axis_encoder_calib_cfg.pole_pairs = 16;
    axis_encoder_calib_cfg.scan_rad_s = 48;
    axis_encoder_calib_cfg.align_current_a = 40;
    axis_encoder_calib_cfg.skip_order = inject && turns == 7 ? 15 : 0;
    axis_encoder_calib_init();
    axis_encoder_calib_cmd.run = true;
    axis_encoder_calib_output_t *o = &axis_encoder_calib_output;
    int theta=0, prev=0;
    for (unsigned k=0;k<axis_encoder_calib_timeout_ms()*20u;k++) {
        theta += (int16_t)(o->theta_e-prev);
        prev=o->theta_e;
        double x=41251+theta/16., y=50300+theta/16.*.96;
        double a=x*6.283185307179586/65536, b=y*6.283185307179586/65536;
        axis_encoder_calib_fb.pri_raw=(uint16_t)(sign*lround(x-75*sin(2*a)+10*cos(4*a)
            +21*sin(a+b)-9*cos(a+b)+15*sin(a-b)+11*cos(a-b)
            +inject*(12.81*cos(15*a+.4)+4*sin(16*a))));
        axis_encoder_calib_fb.sec_raw=stuck?0:(uint16_t)lround(y);
        axis_encoder_calib_fb.pri_valid=axis_encoder_calib_fb.sec_valid=true;
        axis_encoder_calib_loop();
        if(o->state!=AXIS_ENCODER_CALIB_RUNNING) break;
    }
    if(stuck) {
        assert(o->state==AXIS_ENCODER_CALIB_FAILED);
        return;
    }
    assert(o->state==AXIS_ENCODER_CALIB_DONE);
    const int expected[]={21,-9,15,11};
    for(int j=0;j<4;j++) assert(fabs(o->result.table.pair_q6[j]/64.-expected[j])<2);
    assert(fabs(o->result.electrical_zero-41251.)<2);
    const axis_encoder_table_t *t = &o->result.table;
    for (unsigned h=15;inject && h<=16;h++) {
        double s=0,c=0;
        for (unsigned i=0;i<64;i++) {
            double a=i*h*6.283185307179586/64;
            s+=t->error_q6[i]*sin(a);
            c+=t->error_q6[i]*cos(a);
        }
        double amp=hypot(s,c)/(32*64);
        if (h==15 && turns==7) assert(amp<.01);
        else assert(fabs(amp-(h==15?12.81:4))<.3);
    }
    if (inject && turns!=7) return; // 未剔除时仅检查制表频谱
    // 未参与校准的相位也要成立。
    for(int j=0;j<2500;j++) {
        double x=j*65536./100, y=.96*x+50300-.96*41251;
        double a=x*6.283185307179586/65536,b=y*6.283185307179586/65536;
        uint16_t raw=(uint16_t)lround(x-75*sin(2*a)+10*cos(4*a)
            +21*sin(a+b)-9*cos(a+b)+15*sin(a-b)+11*cos(a-b)
            +inject*4*sin(16*a));
        float basis[4],v=0;
        axis_encoder_basis(raw,(uint16_t)lround(y),basis);
        for(int i=0;i<4;i++) v+=basis[i]*o->result.table.pair_q6[i]/64;
        int corrected=axis_encoder_table_correct(&o->result.table,raw)-lround(v);
        assert(abs((int16_t)(corrected-lround(x)))<6);
    }
}

int main(void){
    unsigned cases=0;
    for(int p=3;p<=32;p++)for(int dir=-1;dir<=1;dir+=2)for(int i=0;i<3;i++){
        int zero=(int[]){0,65500,8781}[i];
        float s=(float[]){0,-78,48}[i],c=(float[]){0,12,-23}[i];
        axis_encoder_calib_cfg.pole_pairs=p;
        axis_encoder_calib_cfg.scan_rad_s=p*(i==0?.75f:1.6f+i*.4f);
        axis_encoder_calib_cfg.align_current_a=3+i*8;
        axis_encoder_calib_init();
        axis_encoder_calib_cmd.run=true;
        axis_encoder_calib_output_t *o=&axis_encoder_calib_output;
        int prev=0,theta=0;
        float last_id=0;
        for(unsigned k=0;k<axis_encoder_calib_timeout_ms()*20u;k++){
            theta+=(int16_t)(o->theta_e-prev);
            prev=o->theta_e;
            double x=zero+theta/(double)p, a=x*6.283185307179586/65536;
            axis_encoder_calib_fb.pri_raw=(uint16_t)(dir*lround(x+s*sin(2*a)+c*cos(2*a)
                +12*sin(4*a)+5*cos(16*a)+3*sin(24*a)));
            axis_encoder_calib_fb.pri_valid=true;
            axis_encoder_calib_loop();
            if(k<16000) {
                assert(o->id>=last_id && o->id<=axis_encoder_calib_cfg.align_current_a);
                last_id=o->id;
            }
            if(o->state!=AXIS_ENCODER_CALIB_RUNNING)break;
        }
        assert(o->state==AXIS_ENCODER_CALIB_DONE && o->result.pri_reverse==(dir<0));
        assert(fabs((double)(int16_t)(o->result.electrical_zero-zero))<=2);
        assert(fabs(o->result.sin2_counts-s)<2 && fabs(o->result.cos2_counts-c)<2);
        const axis_encoder_table_t *t=&o->result.table;
        assert(t->length==64 && axis_encoder_table_valid(t,p));
        for (unsigned j=0;j<64;j++) {
            double a=(t->origin+1024*j)*6.283185307179586/65536;
            double expected=s*sin(2*a)+c*cos(2*a)+12*sin(4*a)+5*cos(16*a);
            assert(fabs(t->error_q6[j]/64.0-expected)<2);
        }
        cases++;
    }
    axis_encoder_table_t t={.length=64,.origin=65024};
    t.error_q6[63]=-64*10;
    t.error_q6[0]=64*10;
    assert(axis_encoder_table_correct(&t,64512)==64512);
    assert(axis_encoder_table_correct(&t,0)==65531);
    t.error_q6[0]=32767;
    assert(!axis_encoder_table_valid(&t,16));
    for(int sign=-1;sign<=1;sign+=2) {
        test_pair(sign,7,0,0);
        test_pair(sign,5,0,0);
        test_pair(sign,7,1,0);
        test_pair(sign,5,0,1);
        test_pair(sign,7,0,1);
    }
    printf("PASS partial-turn pair calibration, held-out phases and stuck secondary\n");
    printf("PASS %u cases including scans longer than 10 s, 64-point LUT and wrap\n",cases);
}
