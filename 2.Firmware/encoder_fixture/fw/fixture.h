#include "fixture_lane.h"
#include "gd_sweep.h"
#include "fixture_temp.h"
#include "axis_protection.h"
extern volatile uint32_t diag10[8];
extern volatile unsigned selected, fixture_c, drag_drops, fixture_reason;
extern volatile uint32_t live_regs[2][60];
extern volatile uint32_t cal[2][16];
extern bool fixture_park_b(void),fixture_finish(unsigned i);
extern unsigned fixture_program(unsigned i);
extern volatile unsigned fixture_reason;
// Pack A in low, B in high half including invalid sentinel 256.
static unsigned tail_word(unsigned n){
    if(FIX_MASK==3u)return live_regs[0][n] | (live_regs[1][n]<<16);
    return live_regs[FIX_MASK==1u?0:1][n];
}
static bool tail_safe(unsigned i){
    if(live_regs[i][40]!=8)return false;
    for(unsigned n=0;n<4;n++){
        if(live_regs[i][43+4*n]>15 || live_regs[i][45+4*n]!=0)return false;
    }
    return true;
}
static void fixture_poll(void) {
    static unsigned manual,stopped_after_failure,writing,pending,result[2];
    static TickType_t marked;
    if((manual==1 || manual==5) && xTaskGetTickCount()-marked>=pdMS_TO_TICKS(550)){
        bool ok=fixture_finish(writing);
        manual=(manual==1 && ok)?2:3;
        result[writing]=manual;
        if(pending && manual==2){
            pending=0; writing=1;
            manual=fixture_program(writing);
            result[writing]=manual;
            marked=xTaskGetTickCount();
        }
    }
    static unsigned sent,locked,base;
    uint32_t state=0;
    gd_sweep_read(0x2624,&state);
    unsigned allowed=(cal[0][0]==3) | ((cal[1][0]==3)<<1) | (fixture_c<<2);
    for(unsigned i=0;i<3;i++) if((gd_diag[1]>>(8+8*i))&255) allowed&=~(1u<<i);
    const unsigned err=sys_error_bits(sys_errors())&~(1u<<12);
    const unsigned v=gd_diag[11],m=gd_diag[12],d=gd_diag[13];
    const unsigned stage=gd_stage,gate=gd_gate_failure,ov=gd_diag[15],dma=gd_diag[16];
    const float bus_v=axis_ops.read_vbus();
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
        unsigned failed=0;
        bool terminal=true;
        for(unsigned i=0;i<2;i++)if(FIX_ENABLED(i)){
            if(cal[i][0]==13)failed|=1u<<i;
            else if(cal[i][0]!=12)terminal=false;
        }
        if(op==0 && !stopped_after_failure && state==6 && terminal && failed &&
           !axis_ops.read_pwm_state() && selected==FIX_MASK && locked){
            stopped_after_failure=1;
            marked=xTaskGetTickCount();
        }
        unsigned wanted=FIX_MASK==3u && op>=0xd1 && op<=0xd3 ? op&3u :
                        FIX_MASK==2u && op==0xb7 ? 2u : 0u;
        if(wanted && !manual && !monitor_only){
            manual=4;
            bool safe=terminal && (failed&wanted)==wanted;
            for(unsigned i=0;i<2;i++)if(FIX_ENABLED(i)){
                if(cal[i][4]!=1 || cal[i][9])safe=false;
                if(wanted&(1u<<i)){
                    result[i]=4;
                    if(cal[i][5] || (cal[i][7]&0xf0)!=0x20 || !(cal[i][8]&2) || !tail_safe(i))safe=false;
                }
            }
            if(safe && stopped_after_failure && locked && selected==FIX_MASK && state==6 && healthy &&
               !diag10[0] && !fixture_reason && sys_idle_confirmed() && !axis_ops.read_pwm_state() &&
               xTaskGetTickCount()-marked>=pdMS_TO_TICKS(450) &&
               xTaskGetTickCount()-marked<pdMS_TO_TICKS(90000) && fixture_park_b()){
                writing=(wanted&1u)?0:1;
                pending=wanted==3u;
                manual=fixture_program(writing);
                result[writing]=manual;
                if(pending && (manual==1 || manual==5))result[1]=0;
                marked=xTaskGetTickCount();
            }
        }
        else if(!op) {if((state==2||state==3)&&!diag10[0]){diag10[0]=512;diag10[1]=gd_diag[0];}locked=1;gd_sweep_write(0x2624,0);}
        else if(op==8) gd_sweep_write(0x2624,0x50494e47);
        else if(!locked && op==FIX_MASK && (allowed&FIX_MASK)==FIX_MASK && !state && healthy && m>816 && d>827 && sys_idle_confirmed()){
            locked=1;selected=FIX_MASK;base=drag_drops;
            if(gd_sweep_write(0x2624,0x49444131))gd_sweep_write(0x2624,0x49444631);
        }
    }
    if(++sent%20) return;
    uint32_t peak=0;gd_sweep_read(0x2627,&peak);
    uint32_t packet[]={FIX_MAGIC,gd_diag[0],state,axis_ops.read_pwm_state(),allowed,
        cal[0][0],cal[1][0],cal[0][7],cal[1][7],cal[0][5],cal[1][5],
        (v<<16)|(unsigned)(bus_v*(4095.f/102.3f)+0.5f),m,d,drag_drops,err,gd_stage,sys_idle_confirmed(),(gd_diag[17]&0xffffffu)|(fixture_reason<<24),gd_gate_failure,
        FIX_MASK==3u ? tail_word(40)|(result[0]<<8)|(result[1]<<24) : tail_word(40)|(manual<<16),tail_word(43),tail_word(45),tail_word(47),tail_word(49),
        tail_word(51),tail_word(53),tail_word(55),tail_word(57),
        diag10[0] | (monitor_only ? 0x80000000u : 0u),diag10[1],diag10[2],diag10[3],diag10[4],diag10[5],diag10[6],diag10[7],peak};
    // Prior to arm the tail count word carries the two verified XY profiles.
    if(!selected && !state)packet[20]=cal[0][3] | (cal[1][3]<<16);
    SEGGER_RTT_WriteSkipNoLock(0,packet,sizeof packet);
}
