// Selected channels are frozen before arm. Losing a selected lane during
// motion stops the trial. A missing lane at startup never enters that mask.
extern volatile uint32_t cal[2][16],request_xy,cancel_xy;
volatile unsigned selected,after_xy,fixture_reason;
static bool reject_lane(unsigned i,unsigned why){
    fixture_reason=16u*(i+1)+why;
    return false;
}
static int32_t history[2][16],travel[2],dir[2];
static uint16_t last[2];
static unsigned lost[2];
enum { CRUISE=53000, START_CAL=243000, POST=160000, DEADLINE=2043000 };
static bool qualify_xy(unsigned t,unsigned fresh,unsigned a,unsigned b){
    if (cancel_xy || !selected) return false;
    bool complete=true;
    for(unsigned i=0;i<2;i++){
        if(!(selected&(1u<<i))) continue;
        if(cal[i][0]!=12) complete=false;
        bool valid=fresh&(1u<<i);
        if(!valid && (!t || ++lost[i]>5))return reject_lane(i,1);
        unsigned raw=valid?(i?b:a):last[i];
        int d=(int16_t)(raw-last[i]);
        last[i]=raw;
        if(t && (d>512 || d< -512)) return reject_lane(i,2);
        if(valid)lost[i]=0;
        if(t<CRUISE || (after_xy && t>=after_xy+POST)) continue;
        unsigned k=t-CRUISE;
        travel[i]+=d;
        if(k%250==0){
            unsigned slot=(k/250)%16;
            int delta=travel[i]-history[i][slot];
            history[i][slot]=travel[i];
            if(k>=4000){
                if(!dir[i]) dir[i]=delta<0?-1:1;
                int err=delta*dir[i]-65536;
                unsigned mag=err<0?-err:err;
                if(mag>(request_xy?17536u:910u))return reject_lane(i,3);
            }
        }
    }
    if(t==START_CAL){
        for(unsigned i=0;i<2;i++) if(selected&(1u<<i)){
            if(!dir[i] || cal[i][0]!=3 || cal[i][4] || cal[i][5] || (cal[i][2]&48)) return reject_lane(i,4);
        }
        request_xy=selected;
    }
    if(request_xy && complete && !after_xy)after_xy=t;
    return after_xy || t<DEADLINE;
}
