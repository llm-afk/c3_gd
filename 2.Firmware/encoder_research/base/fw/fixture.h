#include "gd_sweep.h"
#include "axis_protection.h"
extern volatile uint32_t diag10[8];
extern volatile unsigned selected, fixture_c, drag_drops, fixture_reason;
extern volatile uint32_t live_regs[2][60];
extern volatile uint32_t cal[2][16];
static void fixture_poll(void) {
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
       && bus_ok && m>462 && m<2700 && d>473 && d<2700;
    const unsigned drops=drag_drops;
    if ((state==2 || state==3) && (!healthy || base!=drops)) {
        if(!diag10[0]){
            diag10[0]=(stage!=3)|((!!err)<<1)|((!!gate)<<2)|((!!ov)<<3)|((!!dma)<<4)|
                      ((!bus_ok)<<5)|((m<=462||m>=2700)<<6)|((d<=473||d>=2700)<<7)|((base!=drops)<<8);
            diag10[1]=gd_diag[0];diag10[2]=v|(m<<16);diag10[3]=d;diag10[4]=err;
        }
        gd_sweep_write(0x2624,0);
    }
    uint8_t msg[4];
    if (SEGGER_RTT_ReadNoLock(0,msg,4)==4 && msg[0]==0xca && msg[1]==0x71 && (msg[2]^msg[3])==255) {
        unsigned op=msg[2];
        if(!op) {if((state==2||state==3)&&!diag10[0]){diag10[0]=512;diag10[1]=gd_diag[0];}locked=1;gd_sweep_write(0x2624,0);}
        else if(op==8) gd_sweep_write(0x2624,0x50494e47);
        else if(!locked && op==2 && (op&allowed)==op && !state && healthy && m>816 && d>827 && sys_idle_confirmed()){
            locked=1;selected=op;base=drag_drops;
            if(gd_sweep_write(0x2624,0x49444131))gd_sweep_write(0x2624,0x49444631);
        }
    }
    if(++sent%20) return;
    uint32_t peak=0;gd_sweep_read(0x2627,&peak);
    uint32_t packet[]={0x31434645,gd_diag[0],state,axis_ops.read_pwm_state(),allowed,
        cal[0][0],cal[1][0],cal[0][7],cal[1][7],cal[0][5],cal[1][5],
        v,m,d,drag_drops,err,gd_stage,sys_idle_confirmed(),(gd_diag[17]&0xffffffu)|(fixture_reason<<24),gd_gate_failure,
        live_regs[1][40],live_regs[1][43],live_regs[1][45],live_regs[1][47],live_regs[1][49],
        live_regs[1][51],live_regs[1][53],live_regs[1][55],live_regs[1][57],
        diag10[0],diag10[1],diag10[2],diag10[3],diag10[4],diag10[5],diag10[6],diag10[7],peak};
    SEGGER_RTT_WriteSkipNoLock(0,packet,sizeof packet);
}
