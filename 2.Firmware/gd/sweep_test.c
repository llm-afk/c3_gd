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
    CHECK(rd(0x262c)==10000 && rd(0x262a)==0x47440106 && rd(0x262b)==0);
    CHECK(!sys_request(SYS_ENABLE) && !sys_request(SYS_IDENTIFY) && !sys_request(SYS_CALIBRATE));
    CHECK(!wr(0x2624,0x46574431) && !wr(0x2624,0x41524d31));
    CHECK(!wr(0x2620,3001));
#ifdef GD_SHORT_BC
#ifdef GD_OBSERVE20
#ifdef GD_PLANE_TEST
    const unsigned plateau=700;
#else
    const unsigned plateau=500;
#endif
    CHECK(!wr(0x2620,plateau+1) && !wr(0x2621,1001) && !wr(0x2622,10001) && !wr(0x2623,20001));
    CHECK(wr(0x2620,plateau) && wr(0x2621,1000) && wr(0x2622,10000) && wr(0x2623,20000));
#elif defined(GD_SLOW_RAMP)
#ifdef GD_RAMP300
    const unsigned cap=300, start_mv=150;
#else
    const unsigned cap=150, start_mv=100;
#endif
    CHECK(!wr(0x2620,cap+1) && !wr(0x2621,501) && !wr(0x2622,10001) && !wr(0x2623,10001));
    CHECK(wr(0x2620,cap) && wr(0x2621,500) && wr(0x2622,10000) && wr(0x2623,10000));
#else
    CHECK(!wr(0x2620,101) && !wr(0x2622,10001));
#ifdef GD_A2_RUN
    CHECK(!wr(0x2623,10001));
    CHECK(wr(0x2620,100) && wr(0x2621,1000) && wr(0x2622,10000) && wr(0x2623,10000));
#else
    CHECK(wr(0x2620,100) && wr(0x2621,1000) && wr(0x2622,10000) && wr(0x2623,200));
#endif
#endif
#else
    CHECK(wr(0x2620,250) && wr(0x2621,2000) && wr(0x2622,1000) && wr(0x2623,1000));
#endif
    CHECK(wr(0x2624,0x41524d31));
    CHECK(!wr(0x2620,100));
#ifdef GD_SHORT_BC
    if (!strcmp(argv[1],"reverse")) {
        CHECK(!wr(0x2624,0x52455631) && !enabled);
        return 0;
    }
#endif
    if (!strcmp(argv[1],"expire")) {
        ticks(2010,true);
        CHECK(!wr(0x2624,0x46574431) && !enabled && rd(0x2624)==7);
        return 0;
    }
    CHECK(wr(0x2624,!strcmp(argv[1],"reverse")?0x52455631:0x46574431));
    ticks(5,true);
    CHECK(rd(0x262b)==1 && enabled && rd(0x2624)==3 && !axis_fb.encoder.pri_valid);
    CHECK(!wr(0x2623,3000) && !wr(0x2624,0x46574431));
    if (!strcmp(argv[1],"loss")) {
        ticks(105,true);
        CHECK(!enabled && rd(0x2624)==7);
    } else if (!strcmp(argv[1],"abort")) {
        CHECK(wr(0x2624,0)); ticks(2,true);
        CHECK(!enabled && rd(0x2624)==5);
    } else if (!strcmp(argv[1],"current")) {
        injected_a=rd(0x2622)*.001f+.1f;
        ticks(2,true);
        CHECK(!enabled && rd(0x2624)==6 && axis_fb.fault==AXIS_FAULT_CURRENT);
        CHECK(rd(0x262d)>0 && rd(0x262e)>=1000 && rd(0x262f)!=UINT32_MAX);
    } else if (!strcmp(argv[1],"break")) {
        platform_trip=AXIS_FAULT_BREAK;
        ticks(2,true);
        CHECK(!enabled && rd(0x2624)==6);
    } else if (!strcmp(argv[1],"ntc")) {
        temp=NAN;
        ticks(4,true);
        CHECK(!enabled && rd(0x2624)==6);
    } else {
        for(int k=0;k<1050 && enabled;k++) {
            CHECK(wr(0x2624,0x50494e47));
            ticks(20,true);
        }
        CHECK(!enabled && rd(0x2624)==4 && rd(0x2625)>120 && changed_pwm);
    }
#ifdef GD_SHORT_BC
    CHECK(!wr(0x2624,0x41524d31));
#endif
    CHECK(rd(0x2629)==1 && rd(0x2625)>0 && rd(0x2700)==0);
#ifdef GD_A2_RUN
#ifdef GD_SLOW_RAMP
    if (rd(0x2624)==4) {
        for (unsigned j=0;j<128;++j) {
            unsigned mv=rd(0x2700+j*8+7)>>16;
            CHECK(mv<=cap);
            if(j==12) CHECK(mv>=start_mv-1 && mv<=start_mv);
            if(j==64) CHECK(mv>=(start_mv+cap)/2-1 && mv<=(start_mv+cap)/2+2);
            if(j==110) CHECK(mv>=cap-1);
            if(j==127) CHECK(!mv);
        }
    }
#endif
#ifdef GD_OBSERVE20
    if (rd(0x2624)==4) {
        CHECK(rd(0x2625)==128 && rd(0x2700+127*8)==208999);
        for (unsigned j=0;j<128;j++) {
            unsigned mv=rd(0x2700+j*8+7)>>16;
            CHECK(mv<=plateau);
            if (j>=2 && j<=125) CHECK(mv==plateau);
            if (j==127 || !j) CHECK(mv==0);
        }
    }
#else
    if (rd(0x2624)==4) CHECK(rd(0x2625)==128 && rd(0x2700+127*8)==108999);
#endif
#else
    for (unsigned j=0;j<64 && j<rd(0x2625);++j) CHECK(rd(0x2700+j*8)==j);
#endif
    ticks(200,true);
    CHECK(rd(0x262b)==0 && !enabled && starts==1 && !wr(0x2624,0x50494e47));
    printf("PASS SDO sweep %s, one start, bridge off\n",argv[1]);
}
