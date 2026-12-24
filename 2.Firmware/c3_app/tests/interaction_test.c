// Reproducible interaction sequences using the real control, PDO and motor model.
#define PDO_SIM
#include "pdo_test.c"

static uint32_t seed = 0x31433353u;
static uint64_t ticks, frames;
static unsigned stops[8];

static unsigned draw(unsigned limit)
{
    seed ^= seed << 13;
    seed ^= seed >> 17;
    seed ^= seed << 5;
    return seed % limit;
}

static void step(unsigned n)
{
    sim_step(n);
    ticks += n;
    CHECK(isfinite(axis_fb.iq_measured_a) && isfinite(axis_fb.position_rad));
    CHECK(isfinite(axis_fb.output_torque_nm) && isfinite(axis_fb.speed_rad_s));
}

static void message(unsigned action, float torque)
{
    uint8_t data[16]={0}, reply[20];
    memcpy(data+8,&torque,4);
    CHECK(sim_frame(0x101,data,16,reply)==20);
    if (action) {
        uint8_t request[8]={CS_W_2,2,0x20,0,action};
        CHECK(sim_frame(0x601,request,8,reply)==8 && reply[0]==CS_W_ACK);
        ++frames;
    }
    ++frames;
}

static void recover(void)
{
    CHECK(!enabled && (axis_fb.state == AXIS_IDLE && axis_fb.fault_latched));
    bad_encoder=false;
    temp=25;
    step(100);
    CHECK(!axis_fb.fault_active);
    message(0,0);
    CHECK(sys_request(SYS_CLEAR));
    step(230);
    CHECK(!enabled && axis_fb.state==AXIS_IDLE && !axis_fb.fault);
}

static void cycle(void)
{
    const float target = draw(2) ? .15f : -.15f;
    const unsigned before=starts;
    CHECK(!enabled && !sys_params_busy());
    message(SYS_ENABLE,target);
    step(4+draw(18));
    CHECK(enabled && axis_fb.state==AXIS_MIT);
    const unsigned count=5+draw(36);
    for (unsigned j=0;j<count;++j) {
        message(0,target);
        step(3+draw(28));
        CHECK(enabled && axis_cmd.mit.torque_nm==target);
    }
    const unsigned stop=draw(8);
    ++stops[stop];
    switch (stop) {
        case 0: case 1: case 2:
            step(draw(600));
            CHECK(enabled && axis_cmd.mit.torque_nm==target);
            message(SYS_DISABLE,target);
            break;
        case 3:
            message(0,NAN);
            step(5);
            CHECK(sys_fb.result==3);
            break;
        case 4:
            bad_encoder=true;
            step(5);
            CHECK(axis_fb.fault==AXIS_FAULT_ENCODER);
            recover();
            break;
        case 5:
            temp=150;
            step(8);
            CHECK(axis_fb.fault==AXIS_FAULT_TEMPERATURE && !enabled);
            temp=71;
            step(140);
            CHECK(axis_fb.fault_latched && !enabled);
            CHECK(sys_request(SYS_ENABLE));
            step(2);
            CHECK((sys_action_receipt()&65535)==(OP_REJECTED<<8|SYS_ENABLE));
            CHECK(!enabled && axis_fb.fault_latched);
            temp=25;
            step(230);
            CHECK(!axis_fb.fault_latched && !enabled && axis_fb.state==AXIS_IDLE);
            CHECK(axis_cmd.mit.torque_nm==0);
            break;
        case 6:
            CHECK(sys_request(SYS_ENABLE));
            step(2);
            CHECK((sys_action_receipt()&65535)==(OP_REJECTED<<8|SYS_ENABLE));
            CHECK(enabled && starts==before+1);
            CHECK(sys_request(SYS_DISABLE));
            break;
        case 7:
            for (unsigned i=0; i<260; ++i) {
                plant();
                axis_fast_loop();
            }
            step(5);
            CHECK(axis_fb.fault==AXIS_FAULT_TIMEOUT);
            recover();
            break;
    }
    step(8);
    CHECK(!enabled && axis_fb.state==AXIS_IDLE && !axis_fb.pwm_enabled);
    CHECK(!(test_word() & 0x6002u));
    message(0,0);
    message(0,0);
    step(4+draw(25));
    CHECK(starts==before+1 && !enabled);
}

int main(int argc, char **argv)
{
    const unsigned loops=argc>1 ? (unsigned)strtoul(argv[1],NULL,10) : 100;
    if (argc>2) seed=(unsigned)strtoul(argv[2],NULL,0);
    sim_init();
    for (unsigned i=1; i<=loops; ++i) {
        cycle();
        if (i%10000==0 || i==loops) {
            printf("cycles=%u fast_ticks=%llu frames=%llu trips=%u seed=%08x\n",i,
                   (unsigned long long)(ticks*(AXIS_FAST_HZ/AXIS_SLOW_HZ)+(uint64_t)stops[7]*260),
                   (unsigned long long)frames,sys_fault_status.trips,seed);
            fflush(stdout);
        }
    }
    CHECK(sys_fault_status.trips==stops[4]+stops[5]+stops[7]);
    printf("PASS PDO and SDO, fault injection, cancellation and recovery\n");
    return 0;
}
