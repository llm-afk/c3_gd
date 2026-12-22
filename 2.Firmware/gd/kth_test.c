#include "kth.h"
#include <assert.h>
#include <stdio.h>

static uint32_t frame(unsigned angle)
{
    unsigned rem = angle << 8;
    for (int bit=15; bit>=0; --bit)
        if (rem & (256u<<bit)) rem ^= 0x107u<<bit;
    return (angle<<8) | (rem^0x55u);
}
static unsigned ticks, bad, unlocked, regs[256];
uint32_t kth_cycles(void) { return ++ticks; }
bool kth_transfer(unsigned ch, uint32_t tx, uint32_t *rx)
{
    assert(ch < KTH_COUNT);
    *rx = 0;
    unsigned reg = (tx>>16)&255;
    if (!tx) {
        *rx = frame(1234+ch) ^ (bad && ch==1);
        return !bad || ch!=2;
    }
    if (tx==0x20240101) unlocked=1;
    else if (tx==0x20241231) unlocked=0;
    else if (tx>>24==0x11) *rx=frame(regs[reg]);
    else {
        assert(unlocked && tx>>24==0x33);
        if (bad) return false;
        regs[reg]=(tx>>8)&255;
    }
    return true;
}
#include "kth_dma_mock.h"
int main(void)
{
    uint16_t angle;
    for (unsigned i=0;i<=65535;i++) {
        assert(kth_angle(frame(i),&angle)==KTH_OK && angle==i);
        for (unsigned j=0;j<32;j++)
            assert(kth_angle(frame(i)^(1u<<j),&angle)!=KTH_OK && angle==i);
    }
    uint8_t actual;
    regs[0x19]=KTH_YZ;
    assert(kth_setup_axis(KTH_A,0,&actual)==KTH_OK && actual==KTH_YZ && !unlocked);
    assert(kth_setup_axis(KTH_B,KTH_XZ,&actual)==KTH_OK && actual==KTH_XZ && !unlocked);
    assert(kth_setup_axis(KTH_C,KTH_4Z,&actual)==KTH_OK && actual==KTH_4Z && !unlocked);
    bad=1;
    assert(kth_configure(KTH_C,KTH_4Z)==KTH_TIMEOUT && !unlocked);
    test_dma();
    puts("PASS KTH angles, plane readback, relock, parallel DMA ordering and fault containment");
}
