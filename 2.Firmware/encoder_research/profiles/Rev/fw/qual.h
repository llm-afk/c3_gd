// Selected channels are frozen before arm. Losing a selected lane during
// motion stops the trial. A missing lane at startup never enters that mask.
extern volatile uint32_t cal[2][16],request_xy,cancel_xy;
volatile unsigned selected,after_xy,fixture_reason;
static bool reject_lane(unsigned i,unsigned why){
    fixture_reason=16u*(i+1)+why;
    return false;
}
static int64_t history[2][8],travel[2];
static int dir[2];
static uint16_t last[2];
static unsigned lost[2];
volatile unsigned fixture_spikes;

enum { CRUISE=53000, START_CAL=243000, POST=160000, DEADLINE=2043000 };
static bool qualify_xy(unsigned t,unsigned fresh,unsigned a,unsigned b){
    if (cancel_xy || selected!=2) return false;

    for(unsigned i=0;i<2;i++){
        if(!(selected&(1u<<i))) continue;
        if(cal[i][0]!=3 || cal[i][5]!=8 || request_xy)return reject_lane(i,4);
        bool valid=fresh&(1u<<i);
        if(!valid && (!t || ++lost[i]>5))return reject_lane(i,1);
        // Diagnostic only. Count all valid B samples, including jumps, in travel.
        int d=0;
        if(valid){
            uint16_t raw=(uint16_t)(i?b:a);
            if(t) d=(int16_t)(raw-last[i]);
            if(d>512 || d< -512) fixture_spikes|=1u<<i;
            last[i]=raw;
            lost[i]=0;
        }
        if(t<CRUISE || t>=537000) continue;
        unsigned k=t-CRUISE;
        travel[i]+=d;
        if(k%125==0){
            unsigned slot=(k/125)%8;
            int delta=(int)(travel[i]-history[i][slot]);
            history[i][slot]=travel[i];
            if(k>=1000){
                if(!dir[i]) dir[i]=delta<0?-1:1;
                int err=delta*dir[i]-65536;
                unsigned mag=err<0?-err:err;
                if(mag>(request_xy?17536u:910u))return reject_lane(i,3);
            }
        }
    }
    return t<589000;
}

