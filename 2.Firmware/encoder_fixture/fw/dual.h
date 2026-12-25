#include "fixture_lane.h"
#include "gd_sweep.h"
// Only in this one-shot XY bench target. Only A/B can issue a calibration transaction.
volatile uint32_t cal[2][16],request_xy,cancel_xy;
static volatile uint16_t cmd_xy[2][2];
static unsigned count_xy[2],tailtick[2];
volatile uint32_t live_regs[2][60]; // 16 valid count/value, errors, event count, raw ring, tail


volatile unsigned fixture_c;
// One tagged read-only parameter block in the temporary App, verified before boot.
static const uint8_t xy_profile[12] = {'G','D','A','B','G','A','I','N',1,0xb4,1,0xb4};
static unsigned profile_value(unsigned i,unsigned field){
 return ((const volatile uint8_t *)xy_profile)[8+2*i+field];
}
static void init_xy(void){
 for(unsigned i=0;i<3;i++){
  uint8_t v,s,g,p,m;
  if(kth_read_reg(i,0x12,&m)||kth_read_reg(i,0x16,&v)||kth_read_reg(i,0x72,&s)||kth_read_reg(i,0x11,&g)||kth_read_reg(i,0x19,&p)){
   if(i<2)cal[i][0]=14;
   continue;
  }
  if((v&~8u)||(s&48)||p!=(i==2?8:6)||gd_sweep_active()||(TIMER_CCHP(TIMER0)&TIMER_CCHP_POEN)){if(i<2)cal[i][0]=14;continue;}
  unsigned axis=i<2?profile_value(i,0):1;
  unsigned gain=i<2?profile_value(i,1):0;
  if(axis!=1 && axis!=2){if(i<2)cal[i][0]=14;continue;}
  uint8_t regs[]={0x16,0x11,0x12,0x0d}, vals[]={FIX_ENABLED(i)?8u:0u,gain,(m&248u)|axis,i==2?0x66:0x88};
  uint32_t rx;
  bool ok=kth_transfer(i,0x20240101u,&rx);
  for(unsigned k=0;k<4 && ok;k++)ok=kth_transfer(i,0x33000000u|((unsigned)regs[k]<<16)|((unsigned)vals[k]<<8),&rx);
  if(!kth_transfer(i,0x20241231u,&rx))ok=false;
  for(unsigned k=0;k<4 && ok;k++){
   uint8_t rd;
   ok=kth_read_reg(i,regs[k],&rd)==KTH_OK && rd==vals[k];
  }
  if(i==2){fixture_c=ok;continue;}
  if(!ok){if(i<2)cal[i][0]=14;continue;}
  v=vals[0];g=vals[1];m=vals[2];
  cal[i][10]=0;cal[i][1]=8;cal[i][2]=s;cal[i][3]=g|(axis<<8);cal[i][12]=p;
  cal[i][5]=v;cal[i][7]=s;
  cal[i][0]=(v==(FIX_ENABLED(i)?8u:0u) && !(s&48) && p==6)?3:14;
 }
}
static void next_xy(unsigned i){
 if(!FIX_ENABLED(i))return;
 volatile uint32_t *l=cal[i];
 unsigned st=l[0],cmd=0;

 bool run=gd_sweep_active() && !cancel_xy;
 if(st==3 && (request_xy&(1u<<i)) && run && !l[4])st=4;
 // Only the target may write. Separate unlock, 0x08 and 0x18 with angle slots.
 if(st>=4 && st<=7 && !run){
  l[13]=14;
  st=st==4?14:st==5?10:8;
 }
 // A register transfer occupies one target angle slot. Never schedule two in succession.
 if(cmd_xy[i][0] && st>=4 && st<=11 && st!=7){
    l[0]=st;cmd_xy[i][0]=cmd_xy[i][1]=0;return;
 }
 switch(st){
 case 4:cmd=0x20240101;break;
 case 5:
  if(!l[1])cmd=0x33160800;
  else if(l[1]==1)l[1]=2;
  else cmd=0x33161800;
  break;
 case 6:case 10:cmd=0x20241231;break;
 case 7:{
   // Control read immediately after trigger. First status at 4 s, then at 1 Hz.
   unsigned t=++count_xy[i];
   if(l[14]){
     // Recheck the terminal status twice during the 400 ms settling interval.
     unsigned dt=t-l[15];
     if(dt==1000u || dt==2000u)cmd=0x11720000;
     else if(dt>=4000u){
       l[13]=l[14]>=3?12:14;
       if(l[13]!=12)cancel_xy=1;
       st=8;
     }
   // Finish before the independent motion deadline (unlock and trigger take several ticks).
   }else if(t>=1799900u){l[13]=15;st=8;cancel_xy=1;}
   else if(t==2 || (t>=39990u && t%10000u==9990u))cmd=0x11160000;
   else if(t>=40000u && t%10000u==0)cmd=0x11720000;
   break;
 }
 case 8:cmd=0x20240101;break;
 case 9:cmd=0x33160000u|((l[13]==12?8u:0u)<<8);break;
 case 11:cmd=0x11160000;break;
 }
 if(st>=12 && st<=15 && l[4] && !gd_sweep_active() && !(TIMER_CCHP(TIMER0)&TIMER_CCHP_POEN) && tailtick[i]<160){
  if(++tailtick[i]%20==0)cmd=(tailtick[i]%40)?0x11720000:0x11160000;
 }
 l[0]=st;
 cmd_xy[i][0]=cmd>>16;cmd_xy[i][1]=(uint16_t)cmd;
}
static void ack_xy(unsigned i,bool ok,uint32_t frame){
 volatile uint32_t *l=cal[i];
 uint16_t v=0;
 unsigned st=l[0];
 if(st>=12 && st<=15){
   unsigned k=tailtick[i]/20;
   if(k>=1 && k<=8){live_regs[i][40+2*k]=frame; live_regs[i][41+2*k]=ok && !(frame>>16) && kth_angle(frame,&v)==KTH_OK?v:256;}
   live_regs[i][40]=k;return;
 }
 if(st==7 || st==11){
  unsigned idx=4+2*(live_regs[i][3]%16);
  live_regs[i][idx]=(st<<16)|cmd_xy[i][0];live_regs[i][idx+1]=frame;live_regs[i][3]++;
  if(cmd_xy[i][0]==0x1116){
   if(ok && !(frame>>16) && kth_angle(frame,&v)==KTH_OK){
    l[5]=v;live_regs[i][1]=v;live_regs[i][0]++;
    if(st==7){if(v!=24){l[13]=14;l[0]=8;cancel_xy=1;}return;}
   }else{live_regs[i][2]++;if(st==7){l[9]++;l[13]=14;l[0]=8;cancel_xy=1;return;}}
  }
 }
 if(!ok){l[9]++;l[13]=14;cancel_xy=1;}
 switch(st){
 case 4:l[1]=0;l[0]=ok?5:10;break;
 case 5:
  if(!l[1]){
    if(!ok || (frame&255)!=8u){l[13]=14;cancel_xy=1;l[0]=10;}
    else {l[1]=1;l[5]=8;}
    break;
  }
  if(!ok || (frame&255)!=24u){l[13]=14;cancel_xy=1;}
  l[4]++;l[5]=frame&255;l[0]=6;break;
 case 6:l[0]=7;break;
 case 7:
  l[6]++;
  if(ok && !(frame>>16) && kth_angle(frame,&v)==KTH_OK){
   unsigned a=(v>>4)&3;
   l[7]=v;
   if(l[5]!=24 || (v&0xc0u) || a==0){l[13]=14;l[0]=8;cancel_xy=1;break;}
   l[8]|=1u<<a;
   if(a==2){l[13]=13;l[0]=8;if(FIX_MASK!=3u)cancel_xy=1;}
   if(a==3){
     if(!(l[8]&2u)){l[13]=14;l[0]=8;cancel_xy=1;}
     else if(!l[14]++)l[15]=count_xy[i];
   }else if(l[14]){l[13]=14;l[0]=8;cancel_xy=1;}
  }else{l[9]++;l[13]=14;l[0]=8;cancel_xy=1;}
  break;
 case 8:l[0]=9;break;
 case 9:l[10]=frame;l[0]=10;break;
 case 10:l[0]=11;break;
 case 11:
  if(ok && !(frame>>16) && kth_angle(frame,&v)==KTH_OK && v==(l[13]==12?8u:0u) && l[13]){
   l[5]=v;l[11]=v;l[0]=l[13];
  }else{l[0]=14;l[11]=256;cancel_xy=1;}
  break;
 }
}

