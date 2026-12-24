#include "gd_sweep.h"
// Only in this one-shot XY bench target. Only A/B can issue a calibration transaction.
volatile uint32_t cal[2][16],request_xy,cancel_xy;
static volatile uint16_t cmd_xy[2][2];

volatile uint32_t live_regs[2][60]; // 16 valid count/value, errors, event count, raw ring, tail


volatile unsigned fixture_c;
static void init_xy(void){
 for(unsigned i=0;i<3;i++){
  uint8_t v,s,g,p,m;
  if(kth_read_reg(i,0x12,&m)||kth_read_reg(i,0x16,&v)||kth_read_reg(i,0x72,&s)||kth_read_reg(i,0x11,&g)||kth_read_reg(i,0x19,&p)){
   if(i<2)cal[i][0]=14;
   continue;
  }
  if(i==1){
    live_regs[1][43]=v;live_regs[1][45]=s;live_regs[1][47]=g;live_regs[1][49]=m;
  }
  if((v&~8u)||(s&48)||p!=(i==2?8:6)||gd_sweep_active()||(TIMER_CCHP(TIMER0)&TIMER_CCHP_POEN)){if(i<2)cal[i][0]=14;continue;}
  uint8_t regs[]={0x16,0x11,0x12,0x0d}, vals[]={i==1?8u:0u,i==0?0xB4u:i==1?0xB4u:0u,(m&248u)|1,i==2?0x66:0x88};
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
  cal[i][10]=0;cal[i][1]=8;cal[i][2]=s;cal[i][3]=g;cal[i][12]=p;
  cal[i][5]=v;cal[i][7]=s;
  cal[i][0]=(v==(i==1?8u:0u) && !(s&48) && p==6)?3:14;
 }
}
static void next_xy(unsigned i){cmd_xy[i][0]=cmd_xy[i][1]=0;}
static void ack_xy(unsigned i,bool ok,uint32_t frame){(void)i;(void)ok;(void)frame;cancel_xy=1;}
