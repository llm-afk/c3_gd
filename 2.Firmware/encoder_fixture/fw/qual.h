// Selected channels are frozen before arm. Losing a selected lane during
// motion stops the trial. A missing lane at startup never enters that mask.
extern volatile uint32_t cal[2][16],request_xy,cancel_xy;
volatile unsigned selected,after_xy,fixture_reason;
static bool reject_lane(unsigned i,unsigned why){
    fixture_reason=16u*(i+1)+why;
    return false;
}
static int32_t history[2][8],travel[2],dir[2];
static uint16_t last[2];
extern bool fixture_b_register_slot(void);
static bool register_gap;
static unsigned lost[2], suspect[2], last_spike[2];
volatile unsigned fixture_spikes;

enum { CRUISE=53000, START_CAL=243000, POST=160000, DEADLINE=2043000 };
static bool qualify_xy(unsigned t,unsigned fresh,unsigned a,unsigned b){
    if (cancel_xy || selected!=2) return false;
    bool complete=true;
    for(unsigned i=0;i<2;i++){
        if(!(selected&(1u<<i))) continue;
        if(cal[i][0]!=12) complete=false;
        bool valid=fresh&(1u<<i);
        if(!valid && (!t || ++lost[i]>5))return reject_lane(i,1);
        // Missing SPI data must never earn extra travel allowance. Only a
        // scheduled B register transaction between two valid angles may do so.
        const int limit=(register_gap && lost[i]==1 && !suspect[i])?1024:512;
        register_gap=!valid && i==1 && lost[i]==1 && request_xy && fixture_b_register_slot();
        unsigned raw=valid?(i?b:a):last[i];
        int d=(int16_t)(raw-last[i]);
        // Only the tracking observer holds a suspect angle. RTT retains the raw word.
        // Recheck against the last accepted value; a return edge is not a new spike.
        if(valid){
            lost[i]=0;
            if(t && (d>limit || d< -limit)){
                if(suspect[i] || (last_spike[i] && t-last_spike[i]<100u))
                    return reject_lane(i,2);
                suspect[i]=1;
                last_spike[i]=t;
                fixture_spikes|=1u<<i;
                d=0;
            }else{
                suspect[i]=0;
                last[i]=raw;
            }
        }
        if(t<CRUISE || (after_xy && t>=after_xy+POST)) continue;
        unsigned k=t-CRUISE;
        travel[i]+=d;
        if(k%125==0){
            unsigned slot=(k/125)%8;
            int delta=travel[i]-history[i][slot];
            history[i][slot]=travel[i];
            if(k>=1000){
                if(!dir[i]) dir[i]=delta<0?-1:1;
                int err=delta*dir[i]-65536;
                unsigned mag=err<0?-err:err;
                if(mag>(request_xy?17536u:910u))return reject_lane(i,3);
            }
        }
    }
    if(t==START_CAL){
        for(unsigned i=0;i<2;i++) if(selected&(1u<<i)){
            if(suspect[i] || !dir[i] || cal[i][0]!=3 || cal[i][4] || cal[i][5]!=(i==1?8u:0u) || (cal[i][2]&48)) return reject_lane(i,4);
        }
        request_xy=selected;
    }
    if(request_xy && complete && !after_xy)after_xy=t;
    return after_xy || t<DEADLINE;
}
