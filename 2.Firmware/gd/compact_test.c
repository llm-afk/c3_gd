#include <assert.h>
#include <limits.h>
#include <stdio.h>
#include <string.h>
#include "axis_counts.h"
#include "c3_image.h"
#include "gd_board.h"
#include "od.h"
#include "com_can.h"
#include "sys_control.h"
#include "sys_params.h"

extern uint32_t fdb_calc_crc32(uint32_t seed,const void *data,size_t n);
volatile uint32_t gd_diag[19],gd_stage;
const OD_entry_t ODList[1]={{0}};
const size_t ODObjsCount=0;
const void *sys_field_value(const void *p,size_t n) { (void)n; return p; }
bool sys_write_config(void *p,const uint8_t *data,unsigned n)
{
    (void)p; (void)data; (void)n; return false;
}

static uint64_t random_word(void)
{
    static uint64_t state=1;
    state=state*6364136223846793005ULL+1442695040888963407ULL;
    return state;
}

int main(void)
{
    uint8_t bytes[1024];
    for (unsigned i=0;i<sizeof bytes;i++) bytes[i]=random_word()>>56;
    assert(c3_crc32("123456789",9)==0xcbf43926u);
    uint32_t crc=c3_crc32(bytes,sizeof bytes);
    for (unsigned i=0;i<=sizeof bytes;i++) {
        uint32_t a=fdb_calc_crc32(0,bytes,i);
        assert(fdb_calc_crc32(a,bytes+i,sizeof bytes-i)==crc);
    }
    for (unsigned i=0;i<20;i++) {
        uint32_t v=0xabcd0000u+i;
        if (i==19) gd_stage=v; else gd_diag[i]=v;
        uint8_t data[4];
        assert(OD_read(0x2600+i,data)==CS_R_ACK_4 && !memcmp(data,&v,4));
        assert(od_write(0x2600+i,data,4)==CS_ERR);
    }
    assert(OD_read(0x2614,bytes)==CS_ERR && OD_read(0x25ff,bytes)==CS_ERR);
    for (int i=0;i<1000000;i++) {
        int64_t x=(int64_t)random_word();
        assert(axis_count_float(x)==(float)x);
        int64_t q=(i%65535)+1, period=q*65536;
        int64_t y=(int64_t)random_word()/2;
        x=y+(int64_t)(int32_t)random_word()/4*period;
        assert(axis_same_position(x,y,period));
        assert(!axis_same_position(x+1,y,period));
        x=(int64_t)(random_word()&0x7fffffffffffULL)*65536;
        assert(axis_same_position(x,0,period)==(x%period==0));
    }
    for (int bit=24;bit<63;bit++) {
        int64_t midpoint=(1LL<<bit)+(1LL<<(bit-24));
        for(int j=-1;j<=1;j++) {
            int64_t x=midpoint+j;
            assert(axis_count_float(x)==(float)x && axis_count_float(-x)==(float)-x);
        }
    }
    assert(axis_count_float(INT64_MIN)==(float)INT64_MIN);
    assert(axis_count_float(INT64_MAX)==(float)INT64_MAX);
    puts("PASS GD incremental CRC, 20 diagnostic words, 1M counts and rounding boundaries");
}
