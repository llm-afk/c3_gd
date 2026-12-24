#include <stdint.h>
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include "kth.h"
#define TIMER_CCHP(x) 0
#define TIMER_CCHP_POEN 32768
#include "dual.h"
#include "qual.h"
static unsigned enabled,mask;
static uint8_t regs[3][256];
bool gd_sweep_active(void){return enabled;}
bool kth_transfer(unsigned i,uint32_t tx,uint32_t *rx){
    assert(i<3); *rx=0;
    if(!(mask&(1u<<i)))return false;
    if(tx>>24==0x33)regs[i][(tx>>16)&255]=tx>>8;
    return true;
}
kth_status_t kth_read_reg(unsigned i,uint8_t r,uint8_t *v){
    if(!(mask&(1u<<i)))return KTH_TIMEOUT;
    *v=regs[i][r];return KTH_OK;
}
static unsigned enc(unsigned v){
    uint16_t u;
    for(unsigned i=0;i<256;i++)if(kth_angle(v*256+i,&u)==KTH_OK)return v*256+i;
    abort();
}
int main(int argc,char **argv){
    mask=atoi(argv[1]);unsigned mode=atoi(argv[2]);
    for(unsigned i=0;i<3;i++){regs[i][25]=i==2?8:6;regs[i][22]=8;regs[i][17]=172;}
    init_xy();selected=mask&3;
    assert(fixture_c==!!(mask&4));
    for(unsigned i=0;i<3;i++)if(mask&(1u<<i)){
        assert(regs[i][17]==(i==0?0xA7:i==1?0xB4:0)&&!regs[i][22]&&regs[i][13]==(i==2?102:136));
    }
    enabled=1;unsigned writes[2]={0},ctrl[2]={0};
    for(unsigned t=0;t<2315000;t++){
        unsigned fresh=mask;
        for(unsigned i=0;i<2;i++){
            unsigned cmd=cmd_xy[i][0],res=0,n=cal[i][6];
            if(!cmd)continue;
            fresh&=~(1u<<i);
            assert(selected&(1u<<i));
            if(cmd==0x3316){
                ctrl[i]=cmd_xy[i][1]>>8;res=ctrl[i];
                if(res==16){writes[i]++;assert(t>START_CAL);}
                if(res==8)assert(cal[i][13]==12);
            }
            if(cmd==0x1116)res=enc(ctrl[i])^(mode==3);
            if(cmd==0x1172)res=enc(mode==2||n<10?16:mode==1?43:50);
            ack_xy(i,true,res);
        }
        next_xy(0);next_xy(1);
        uint16_t rot=(uint64_t)t*65536/4000;
        if(!qualify_xy(t,fresh,rot,mode==4?0:(uint16_t)-rot))break;
        if(after_xy && t>after_xy+POST)break;
    }
    assert(!!after_xy==(!mode && !!selected));
    for(unsigned i=0;i<2;i++){
        assert(writes[i]==(mode!=4 && !!(selected&(1u<<i))));
        if(after_xy && (selected&(1u<<i)))assert(ctrl[i]==8 && cal[i][0]==12);
    }
    printf("mask=%u failure=%u writes=%u/%u post=%u\n",mask,mode,writes[0],writes[1],after_xy);
}
