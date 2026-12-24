#pragma once
#include "kth.h"
#include "axis_timing.h"
#include "SEGGER_RTT.h"

enum { FIXTURE_REPORT_HZ=1, FIXTURE_SAMPLES=AXIS_FAST_HZ/FIXTURE_REPORT_HZ,
       FIXTURE_WAIT=AXIS_SLOW_HZ/FIXTURE_REPORT_HZ };
_Static_assert(AXIS_FAST_HZ%FIXTURE_REPORT_HZ==0 && AXIS_SLOW_HZ%FIXTURE_REPORT_HZ==0,
               "fixture requires whole ticks per report");

static volatile unsigned published[KTH_COUNT], fixture_seq;

// Count each failed slot once, including missing frames and bad headers.
static void fixture_tick(const kth_sample_t *s)
{
    static unsigned bad[KTH_COUNT], ticks;
    for (unsigned i=0;i<KTH_COUNT;i++)
        bad[i]+=s->channel[i].status!=KTH_OK;
    if (++ticks<FIXTURE_SAMPLES) return;
    ticks=0;
    for (unsigned i=0;i<KTH_COUNT;i++) {
        published[i]=bad[i];
        bad[i]=0;
    }
    ++fixture_seq;
}

static char *put_text(char *p,const char *s)
{
    while (*s) *p++=*s++;
    return p;
}
static char *put_num(char *p,unsigned n)
{
    char buf[10];
    unsigned k=0;
    do { buf[k++]='0'+n%10; n/=10; } while(n);
    while(k) *p++=buf[--k];
    return p;
}
static char *put_rate(char *p,unsigned bad,unsigned total)
{
    if (!total) return put_text(p,"--");
    unsigned v=(bad*10000u+total/2)/total;
    p=put_num(p,v/100);
    *p++='.'; *p++='0'+v/10%10; *p++='0'+v%10; *p++='%';
    return p;
}

// Slow task only. No floating-point formatting.
static void fixture_report(unsigned stage)
{
    char line[40], *p=line;
    static unsigned last, wait;
    unsigned snap[KTH_COUNT]={0};
    if (stage!=3) {
        if (++wait<FIXTURE_WAIT) return;
        wait=0;
    } else {
        unsigned seq=fixture_seq;
        if (seq==last) return;
        for (unsigned i=0;i<KTH_COUNT;i++) snap[i]=published[i];
        if (seq!=fixture_seq) return;
        last=seq;
    }
    for (unsigned i=0;i<KTH_COUNT;i++) {
        if (i) *p++=' ';
        *p++='A'+i;
        *p++=':';
        p=put_rate(p,snap[i],stage==3?FIXTURE_SAMPLES:0);
    }
    *p++='\r'; *p++='\n';
    SEGGER_RTT_WriteSkipNoLock(0,line,(unsigned)(p-line));
}
