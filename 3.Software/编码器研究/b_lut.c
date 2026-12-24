// Research only. B ANLC enabled. One positive constant-speed pass at 600 rpm.
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#ifndef N
#define N 128
#endif
#ifndef H
#define H 16
#endif
#define L (121*1000)
_Static_assert((N==128||N==256)&&(H==1||H==16),"tested dimensions only");
typedef struct {int16_t err[H][N];uint16_t lock;bool ready;} Map;
typedef struct {int32_t sum[H][N];uint16_t hits[H][N];} Work;
typedef struct {uint16_t last,field,anchor;int32_t pos,elec,lockSum;unsigned tick;bool bad;} State;
static int delta(uint16_t x,uint16_t y){return ((int)(uint16_t)(x-y+32768))-32768;}
static int rnd(int v,int n){return (v+(v<0?-n/2:n/2))/n;}
static int lerp(int a,int b,int f){return a+rnd((b-a)*f,65536);}
static uint16_t phase(int32_t pos){return (uint16_t)rnd((pos%(121*65536))*4,121);}
static int lookup(const Map *m,uint16_t raw,uint16_t out){
 unsigned x=raw*N,y=out*H,i=x>>16,j=y>>16,k=(i+1)%N,l=(j+1)%H;
 return lerp(lerp(m->err[j][i],m->err[j][k],x&65535),
             lerp(m->err[l][i],m->err[l][k],x&65535),y&65535);
}
// Process at standstill or in background. Never commit a partial map.
static bool finish(Map *m,const Work *w){
 for(unsigned j=0;j<H;j++)for(unsigned i=0;i<N;i++){
   if(w->hits[j][i]<8)return false;
   m->err[j][i]=rnd(w->sum[j][i],w->hits[j][i]);
 }
 for(unsigned j=0;j<H;j++)for(unsigned i=0;i<N;i++){
   int inc=m->err[j][(i+1)%N]-m->err[j][i];
   if(inc>=65536/N)return false;
 }
 return m->ready=true;
}
// Feed contiguous valid RTT frames from first enabled tick. Position computed solely from B.
// Return corrected relative mechanical angle (16-bit turn). No control output.
static bool feed(State *s,Work *w,Map *m,uint16_t b,uint16_t field,bool valid,uint16_t *angle){
 unsigned t=s->tick++;
 if(s->bad||!valid||t>=295000)return !(s->bad=true);
 if(t<2500)return false;
 if(t==2500)s->anchor=b;
 if(t<3000){
   int a=delta(b,s->anchor);
   if(field||a>182||a< -182)s->bad=true;
   s->lockSum+=a;
   if(t==2999){
     m->lock=s->anchor+rnd(s->lockSum,500);
     s->last=b;s->pos=delta(b,m->lock);
   }
   return false;
 }
 int step=delta(b,s->last),de=delta(field,s->field);
 if(step>512||step< -512||de<0||de>657){s->bad=true;return false;}
 s->pos+=step;s->last=b;s->elec+=de;s->field=field;
 if(t<53000)return false;
 uint16_t out=phase(s->pos);
 if(t<53000+L){
   int e=delta(b,m->lock+rnd(s->elec,10));
   if(e>3000||e< -3000||de<654){s->bad=true;return false;}
   unsigned i=((b*N+32768u)>>16)%N,j=((out*H+32768u)>>16)%H;
   w->sum[j][i]+=e;w->hits[j][i]++;
   return false;
 }
 if(!m->ready)return false;
 *angle=b-lookup(m,b,out)-(m->lock-lookup(m,m->lock,0));
 return true;
}
#ifdef REPLAY
#include <stdio.h>
int main(int argc,char **argv){
 static Map m;static Work w;static State s;uint16_t row[10],a;
 if(argc!=3)return 1;
 FILE *f=fopen(argv[1],"rb"),*o=fopen(argv[2],"wb");
 if(!f||!o)return 2;
 uint32_t prev=0;
 while(fread(row,sizeof row,1,f)==1){
   if(row[9]==65535)continue;
   uint32_t us=row[0]|((uint32_t)row[1]<<16);
   if(s.tick&&us-prev!=100)return 3;
   prev=us;
   if(s.tick==53000+L&&!finish(&m,&w))return 4;
   if(feed(&s,&w,&m,row[6],row[4],row[8]&2,&a)&&fwrite(&a,2,1,o)!=1)return 5;
   if(s.bad){fprintf(stderr,"bad %u\n",s.tick);return 6;}
   if(s.tick==295000)break;
 }
 fclose(f);fclose(o);return s.tick!=295000;
}
#endif
