#define main storage_main
#include "../c3_app/tests/params_test.c"
#undef main
static bool wr(unsigned idx, uint32_t value) {
    uint8_t frame[8]={CS_W_4,idx,idx>>8,0};
    memcpy(frame+4,&value,4);
    CHECK(!od_exchange(frame)); // RAM commands must never wait for OP_SAVE
    return frame[0]==CS_W_ACK;
}
static uint32_t rd(unsigned idx) {
    unsigned char data[4]; uint32_t v;
    CHECK(OD_read(idx,data)==CS_R_ACK_4);
    memcpy(&v,data,4); return v;
}
int main(int argc,char **argv) {
    CHECK(argc==2);
    gd_gate_failure=16;
    CHECK(rd(0x2614)==16 && !wr(0x2614,0));
    gd_gate_failure=0;
    memset(memory,0xff,sizeof memory);
    sys_fb.calibrated=sys_params_load();
    ticks(250,true);
    CHECK(sys_idle_confirmed() && !enabled && !axis_fb.encoder.pri_valid);
#ifdef GD_FULL_A
    const unsigned id=0x46414c32, limit=10000;
#elif defined(GD_PHASE_A)
    const unsigned id=0x50484131, limit=10000;
#elif defined(GD_EDGE10)
    const unsigned id=0x45443130, limit=10000;
#else
    const unsigned id=0x5a45524f, limit=1500;
#endif
    CHECK(rd(0x262a)==id && !wr(0x2620,1));
    CHECK(wr(0x2624,0x41524d31) && !wr(0x2624,0x46574431));
    CHECK(rd(0x2622)==limit && wr(0x2624,0x5a45524f));
    ticks(4,true);
    CHECK(enabled && rd(0x262b)==1);
    if (!strcmp(argv[1],"trip")) injected_a=limit/1000.f;
    if (!strcmp(argv[1],"abort")) CHECK(wr(0x2624,0));
    ticks(15,true);
    CHECK(!enabled && !changed_pwm && !rd(0x262b) && rd(0x2629)==1);
    CHECK(!wr(0x2624,0x41524d31) && rd(0x2700)==0x08000800);
    unsigned n=rd(0x2625);
    if (injected_a) {
        CHECK(rd(0x2624)==6 && rd(0x262e)==limit && n<98);
        uint32_t bits; float v=injected_a; memcpy(&bits,&v,4);
        CHECK(rd(0x2700+8*(n-1)+2)==bits);
    } else if (!strcmp(argv[1],"normal")) CHECK(rd(0x2624)==4 && n==98);
    else CHECK(rd(0x2624)==5);
    printf("PASS ZERO %s %u rows\n",argv[1],n);
}
void gd_zero_adc(uint16_t codes[3]) { codes[0]=codes[1]=codes[2]=2048; }
