#include "gd_sweep.h"
extern volatile unsigned selected, fixture_c, drag_drops, fixture_reason;
extern volatile uint32_t cal[2][16];
static void fixture_poll(void) {
    static unsigned sent,locked,base;
    uint32_t state=0;
    gd_sweep_read(0x2624,&state);
    unsigned allowed=(cal[0][0]==3) | ((cal[1][0]==3)<<1) | (fixture_c<<2);
    for(unsigned i=0;i<3;i++) if((gd_diag[1]>>(8+8*i))&255) allowed&=~(1u<<i);
    const unsigned err=sys_error_bits(sys_errors())&~(1u<<12);
    const unsigned v=gd_diag[11],m=gd_diag[12],d=gd_diag[13];
    bool healthy=gd_stage==3 && !err && !gd_gate_failure && !gd_diag[15] && !gd_diag[16]
       && v>1100 && v<1550 && m>462 && m<2700 && d>473 && d<2700;
    if ((state==2 || state==3) && (!healthy || base!=drag_drops)) gd_sweep_write(0x2624,0);
    uint8_t msg[4];
    if (SEGGER_RTT_ReadNoLock(0,msg,4)==4 && msg[0]==0xca && msg[1]==0x71 && (msg[2]^msg[3])==255) {
        unsigned op=msg[2];
        if(!op) {locked=1;gd_sweep_write(0x2624,0);}
        else if(op==8) gd_sweep_write(0x2624,0x50494e47);
        else if(!locked && op<=3 && (op&allowed)==op && !state && healthy && m>816 && d>827 && sys_idle_confirmed()){
            locked=1;selected=op;base=drag_drops;
            if(gd_sweep_write(0x2624,0x49444131))gd_sweep_write(0x2624,0x49444631);
        }
    }
    if(++sent%20) return;
    uint32_t packet[]={0x31434645,gd_diag[0],state,axis_ops.read_pwm_state(),allowed,
        cal[0][0],cal[1][0],cal[0][7],cal[1][7],cal[0][5],cal[1][5],
        v,m,d,drag_drops,err,gd_stage,sys_idle_confirmed(),(gd_diag[17]&0xffffffu)|(fixture_reason<<24),gd_gate_failure};
    SEGGER_RTT_WriteSkipNoLock(0,packet,sizeof packet);
}
