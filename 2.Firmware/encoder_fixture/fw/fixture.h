#include "gd_sweep.h"
#include "fixture_temp.h"
#include "axis_protection.h"
extern volatile uint32_t diag10[8];
extern volatile unsigned selected, fixture_c, drag_drops, fixture_reason;
extern volatile uint32_t live_regs[2][60];
extern volatile uint32_t cal[2][16];
extern bool fixture_park_b(void),fixture_b_finish(void);
extern unsigned fixture_b_program(void);
extern volatile unsigned fixture_reason;
static bool b_tail_safe(void){
    if(live_regs[1][40]!=8)return false;
    for(unsigned n=0;n<4;n++){
        if(live_regs[1][43+4*n]>15 || live_regs[1][45+4*n]!=0)return false;
    }
    return true;
}
static void fixture_poll(void) {
    static unsigned manual,stopped_after_failure;
    static TickType_t marked;
    if((manual==1 || manual==5) && xTaskGetTickCount()-marked>=pdMS_TO_TICKS(550)){
        bool ok=fixture_b_finish();
        manual=(manual==1 && ok)?2:3;
    }
    static unsigned sent,locked,base;
    uint32_t state=0;
    gd_sweep_read(0x2624,&state);
    unsigned allowed=(cal[0][0]==3) | ((cal[1][0]==3)<<1) | (fixture_c<<2);
    for(unsigned i=0;i<3;i++) if((gd_diag[1]>>(8+8*i))&255) allowed&=~(1u<<i);
    const unsigned err=sys_error_bits(sys_errors())&~(1u<<12);
    const unsigned v=gd_diag[11],m=gd_diag[12],d=gd_diag[13];
    const unsigned stage=gd_stage,gate=gd_gate_failure,ov=gd_diag[15],dma=gd_diag[16];
    const float bus_v=v*(3.3f*31.f/4095.f);
    const bool bus_ok=bus_v>axis_protection_cfg.vbus_low_v && bus_v<axis_protection_cfg.vbus_high_v;
    bool healthy=stage==3 && !err && !gate && !ov && !dma
       && bus_ok && fixture_motor_input(m) && d>473 && d<2700;
    // An idle NTC fault allows telemetry only until reset. Never claim idle readiness.
    static bool monitor_only;
    if (!state && !selected && stage==3 && err==(1u<<11) && !axis_ops.read_pwm_state()) {
        monitor_only=true;
        locked=1;
    }
    const unsigned drops=drag_drops;
    if ((state==2 || state==3) && (!healthy || base!=drops)) {
        if(!diag10[0]){
            diag10[0]=(stage!=3)|((!!err)<<1)|((!!gate)<<2)|((!!ov)<<3)|((!!dma)<<4)|
                      ((!bus_ok)<<5)|((!fixture_motor_input(m))<<6)|((d<=473||d>=2700)<<7)|((base!=drops)<<8);
            diag10[1]=gd_diag[0];diag10[2]=v|(m<<16);diag10[3]=d;diag10[4]=err;
        }
        gd_sweep_write(0x2624,0);
    }
    uint8_t msg[4];
    if (SEGGER_RTT_ReadNoLock(0,msg,4)==4 && msg[0]==0xca && msg[1]==0x71 && (msg[2]^msg[3])==255) {
        unsigned op=msg[2];
        if(op==0 && !stopped_after_failure && state==6 && cal[1][0]==13 &&
           !axis_ops.read_pwm_state() && selected==2 && locked){
            stopped_after_failure=1;
            marked=xTaskGetTickCount();
        }
        if(op==0xB7 && !manual && !monitor_only){
            manual=4;
            if(stopped_after_failure && locked && selected==2 && state==6 && healthy &&
               !diag10[0] && !fixture_reason && sys_idle_confirmed() && !axis_ops.read_pwm_state() &&
               cal[1][0]==13 && cal[1][4]==1 && cal[1][5]==0 && cal[1][9]==0 &&
               (cal[1][7]&0xf0)==0x20 && (cal[1][8]&2) && b_tail_safe() &&
               xTaskGetTickCount()-marked>=pdMS_TO_TICKS(450) &&
               xTaskGetTickCount()-marked<pdMS_TO_TICKS(90000) && fixture_park_b()){
                manual=fixture_b_program();
                marked=xTaskGetTickCount();
            }
        }
        else if(!op) {if((state==2||state==3)&&!diag10[0]){diag10[0]=512;diag10[1]=gd_diag[0];}locked=1;gd_sweep_write(0x2624,0);}
        else if(op==8) gd_sweep_write(0x2624,0x50494e47);
        else if(!locked && op==(FIXTURE_EXTERNAL ? 0x42u : 2u) && (allowed&2u) && !state && healthy && m>816 && d>827 && sys_idle_confirmed()){
            locked=1;selected=2;base=drag_drops;
            if(gd_sweep_write(0x2624,0x49444131))gd_sweep_write(0x2624,0x49444631);
        }
    }
    if(++sent%20) return;
    uint32_t peak=0;gd_sweep_read(0x2627,&peak);
    uint32_t packet[]={FIXTURE_EXTERNAL ? 0x32434645u : 0x31434645u,gd_diag[0],state,axis_ops.read_pwm_state(),allowed,
        cal[0][0],cal[1][0],cal[0][7],cal[1][7],cal[0][5],cal[1][5],
        v,m,d,drag_drops,err,gd_stage,sys_idle_confirmed(),(gd_diag[17]&0xffffffu)|(fixture_reason<<24),gd_gate_failure,
        live_regs[1][40]|(manual<<16),live_regs[1][43],live_regs[1][45],live_regs[1][47],live_regs[1][49],
        live_regs[1][51],live_regs[1][53],live_regs[1][55],live_regs[1][57],
        diag10[0] | (monitor_only ? 0x80000000u : 0u),diag10[1],diag10[2],diag10[3],diag10[4],diag10[5],diag10[6],diag10[7],peak};
    SEGGER_RTT_WriteSkipNoLock(0,packet,sizeof packet);
}
