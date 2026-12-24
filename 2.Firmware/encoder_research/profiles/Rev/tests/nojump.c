#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <assert.h>
#include "../fw/qual.h"
volatile uint32_t cal[2][16],request_xy,cancel_xy;
int main(int argc,char**argv){
 assert(argc==2);
 FILE *f=fopen(argv[1],"rb");assert(f);
 selected=2;cal[1][0]=3;cal[1][5]=8;
 uint16_t r[10];unsigned n=0;
 while(fread(r,20,1,f)==1){
  if(!n&&r[9]==65535)continue;
  assert(qualify_xy(n++,r[8]&7,r[5],r[6]));
 }
 fclose(f);
 assert(n>26212&&fixture_spikes==2&&fixture_reason==0);
 printf("replay %u ok\n",n);
 for(unsigned k=0;k<5;k++)assert(qualify_xy(n++,0,0,0));
 assert(!qualify_xy(n++,0,0,0)&&fixture_reason==0x21);
 for(unsigned k=0;k<2000;k++)assert(qualify_xy(CRUISE+k,2,0,(uint16_t)(0u-k*65536u/1000u)));
 for(unsigned k=2000;k<=3000;k++){
  if(!qualify_xy(CRUISE+k,2,0,0)){assert(fixture_reason==0x23);puts("loss and tracking protection ok");return 0;}
 }
 return 1;
}
