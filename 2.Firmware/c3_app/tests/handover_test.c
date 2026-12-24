// Deterministic handover boundaries. Each scenario starts with a fresh model process.
#define PDO_SIM
#include "pdo_test.c"

enum { PERIOD = AXIS_FAST_HZ / AXIS_SLOW_HZ };

static void fast(unsigned n)
{
    for (unsigned i=0; i<n; ++i) {
        plant();
        axis_fast_loop();
    }
}

static void request(uint8_t code)
{
    uint8_t d[8] = {CS_W_2, 2, 0x20, 0, code};
    od_exchange(d);
    CHECK(d[0] == CS_W_ACK);
}

static void gaps(void)
{
    const uint8_t actions[] = {SYS_ENABLE, SYS_ZERO, SYS_CALIBRATE, SYS_IDENTIFY};
    const uint16_t zero = axis_encoder_cfg.pri_zero;
    theta = .5f;
    sim_step(130);
    for (unsigned k=0; k<sizeof actions; ++k) {
        sys_loop(); // Consume the last healthy sample.
        for (unsigned j=0; j<100; ++j) sys_loop();
        request(actions[k]);
        sys_loop();
        CHECK(axis_cmd.state == AXIS_IDLE && sys_fb.result == 2);
        sim_step(8);
        CHECK(!enabled && !starts && axis_encoder_cfg.pri_zero == zero);
        CHECK(sys_fb.calibrated && !sys_fb.dirty_groups);
    }
    for (unsigned i=0; i<2; ++i) {
        request(SYS_ENABLE);
        sys_loop();
        CHECK(axis_cmd.state == AXIS_MIT);
        if (i) {
            fast(1); // Neutral preload has acknowledged the sequence, MOEN remains clear.
            sys_loop();
            CHECK(axis_fb.state == AXIS_MIT && axis_cmd.sequence == axis_fb.sequence && !enabled);
        }
        sys_loop(); // A missing sample must withdraw both kinds of unconfirmed start.
        CHECK(axis_cmd.state == AXIS_IDLE);
        fast(PERIOD);
        sim_step(5);
        CHECK(!enabled && !starts);
    }
    request(SYS_ENABLE);
    sim_step(6);
    CHECK(enabled && starts == 1);
    sys_loop();
    sys_loop();
    CHECK(axis_cmd.state == AXIS_MIT); // A confirmed running action has its own watchdog.
    request(SYS_DISABLE);
    sys_loop();
    CHECK(axis_cmd.state == AXIS_IDLE);
    fast(1);
    CHECK(!enabled && starts == 1);
    puts("PASS missing feedback, unacknowledged and preload-only starts, unconditional disable");
}

static void result(unsigned op, const char *event)
{
    const uint8_t codes[] = {SYS_ZERO, SYS_CALIBRATE, SYS_IDENTIFY};
    CHECK(op < sizeof codes);
    if (op == OP_ZERO) { theta = .5f; sim_step(150); }
    if (op == OP_CALIB) sys_fb.calibrated = false;
    const uint16_t pri = axis_encoder_fb.pri_raw;
    const uint16_t sec = axis_encoder_fb.sec_raw;
    const axis_encoder_cfg_t old_encoder = axis_encoder_cfg;
    const axis_current_cfg_t old_motor = axis_current_cfg;
    request(codes[op]);
    sim_step(1);
    if (op != OP_ZERO) {
        CHECK(enabled);
        for (unsigned i=0; i<26000 && enabled; ++i) sim_step(1);
        if (op == OP_CALIB) CHECK(axis_encoder_calib_output.state == AXIS_ENCODER_CALIB_DONE);
        else CHECK(axis_offline_ident_output.state == AXIS_OFFLINE_IDENT_DONE);
    }
    CHECK(!enabled && sys_fb.op[op] == OP_RUNNING);
    CHECK(!memcmp(&old_encoder,&axis_encoder_cfg,sizeof old_encoder));
    CHECK(!memcmp(&old_motor,&axis_current_cfg,sizeof old_motor));
    CHECK(!sys_fb.dirty_groups && !sys_save_request());
    uint8_t data[4];
    for (unsigned i=0x2118; i<=0x211d; ++i) CHECK(OD_read(i,data) == CS_R_ACK_4 && !memcmp(data,(uint8_t[4]){0},4));
    const bool cancelled = !strcmp(event,"cancel");
    const bool applied = !strcmp(event,"done") || !strcmp(event,"late");
    const bool revoked = !strcmp(event,"revoke");
    if (cancelled) {
        request(SYS_DISABLE);
        sys_loop();
    } else {
        for (unsigned i=0; i<2; ++i) {
            sys_loop();
            if (axis_fb.task_status == AXIS_TASK_PENDING) break;
            fast(PERIOD);
        }
        CHECK(axis_fb.task_status == AXIS_TASK_PENDING && !enabled);
        CHECK(OD_read(0x2110,data) == CS_R_ACK_4 && data[2] == AXIS_TASK_RUNNING && !data[3]);
        CHECK(sys_fb.op[op] == OP_RUNNING && !sys_fb.dirty_groups);
        CHECK(!memcmp(&old_encoder,&axis_encoder_cfg,sizeof old_encoder));
        CHECK(!memcmp(&old_motor,&axis_current_cfg,sizeof old_motor));
        if (revoked) {
            request(SYS_DISABLE);
            sys_loop(); // No ISR since grant. Replacing the published slot revokes it.
        } else if (!strcmp(event,"trip")) {
            platform_trip = AXIS_FAULT_BREAK;
        } else if (!strcmp(event,"invalid")) {
            if (op == OP_ZERO) bad_encoder = true;
            if (op == OP_CALIB) axis_encoder_calib_output.result.table.length = 0;
            if (op == OP_IDENT) axis_offline_ident_output.result.ld_h = NAN;
        } else CHECK(applied);
    }
    // Delay the commit by one raw count. The reference belongs to the request, not the grant.
    if (op == OP_ZERO && applied) theta += 16.f*AXIS_TWO_PI_F/65536;
    fast(1);
    if (!strcmp(event,"late")) {
        request(SYS_DISABLE);
        sys_loop();
        CHECK(sys_fb.op[op] == OP_SUCCESS);
    }
    sim_step(8);
    CHECK(!enabled && !sys_params_status.request && (!!sys_params_status.saved == applied));
    if (applied) {
        CHECK(sys_fb.op[op] == OP_SUCCESS && axis_fb.task_status == AXIS_TASK_SUCCESS);
        CHECK(!sys_fb.dirty_groups && sys_params_status.saved == (1u << (op == OP_IDENT ? PARAM_CURRENT : PARAM_ENCODER)));
        if (op == OP_IDENT) {
            for (unsigned i=0; i<4; ++i) {
                uint8_t live[4];
                CHECK(OD_read(0x2118+i,data) == CS_R_ACK_4 && OD_read(0x2300+i,live) == CS_R_ACK_4);
                CHECK(!memcmp(data,live,4));
            }
            CHECK(old_motor.resistance_ohm != axis_current_cfg.resistance_ohm);
            CHECK(!memcmp(&old_encoder,&axis_encoder_cfg,sizeof old_encoder));
        } else {
            CHECK(!memcmp(&old_motor,&axis_current_cfg,sizeof old_motor));
            if (op == OP_ZERO) {
                CHECK(OD_read(0x211d,data)==CS_R_ACK_4);
                CHECK(!memcmp(data,&axis_encoder_cfg.pri_zero,2) && !memcmp(data+2,&axis_encoder_cfg.sec_zero,2));
                CHECK(old_encoder.pri_zero != axis_encoder_cfg.pri_zero);
                CHECK(axis_encoder_cfg.pri_zero == (uint16_t)-pri && axis_encoder_cfg.sec_zero == sec);
                CHECK(axis_fb.position_rad > 0 && axis_fb.position_rad < .00001f);
                CHECK(old_encoder.electrical_zero == axis_encoder_cfg.electrical_zero);
            } else {
                CHECK(sys_fb.calibrated && OD_read(0x211c,data) == CS_R_ACK_4);
                CHECK(!memcmp(data,&axis_encoder_cfg.electrical_zero,2));
                uint32_t old_cal;
                memcpy(&old_cal,data,4);
                float ratio = 30;
                memcpy(data,&ratio,4);
                CHECK(od_write(0x2251,data,4) == CS_W_ACK);
                CHECK(!sys_fb.calibrated && OD_read(0x211c,data) == CS_R_ACK_4);
                CHECK(!memcmp(data,&old_cal,4));
            }
        }
    } else {
        CHECK(sys_fb.op[op] == (cancelled || revoked ? OP_INTERRUPTED : OP_FAILED));
        CHECK(!memcmp(&old_encoder,&axis_encoder_cfg,sizeof old_encoder));
        CHECK(!memcmp(&old_motor,&axis_current_cfg,sizeof old_motor));
        CHECK(!sys_fb.dirty_groups);
        for (unsigned i=0x2118; i<=0x211d; ++i) CHECK(OD_read(i,data) == CS_R_ACK_4 && !memcmp(data,(uint8_t[4]){0},4));
    }
}


// Interrupt the slow reader after it locked a healthy sample. Only the next complete
// snapshot may expose the trip, while the bridge must already be off in the interrupt.
static void preempt_reader(void)
{
    request(SYS_ENABLE);
    sim_step(6);
    sys_loop();
    fast(1);
    CHECK(enabled && axis_fb.pwm_enabled);
    platform_trip = AXIS_FAULT_BREAK;
    interrupt_expected_iq = 0;
    interrupt_publish = true;
    sys_loop();
    CHECK(!interrupt_publish && !enabled);
    CHECK(axis_fb.pwm_enabled && !axis_fb.fault_latched);
    fast(PERIOD);
    sys_loop();
    CHECK(!axis_fb.pwm_enabled && axis_fb.fault == AXIS_FAULT_BREAK);
    CHECK(axis_cmd.state == AXIS_IDLE && !enabled);
    puts("PASS ADC preemption: immediate shutdown and coherent reader-owned snapshot");
}

static void fault_at(unsigned kind, unsigned offset)
{
    const axis_fault_t faults[] = {AXIS_FAULT_BREAK, AXIS_FAULT_UNDERVOLTAGE, AXIS_FAULT_CURRENT,
                                   AXIS_FAULT_ENCODER, AXIS_FAULT_PWM_DEADLINE};
    CHECK(kind < sizeof faults/sizeof faults[0] && offset < PERIOD);
    const axis_fault_t cause = faults[kind];
    request(SYS_ENABLE);
    sim_step(5);
    CHECK(enabled && axis_fb.pwm_enabled);
    sys_loop();
    fast(offset);
    if (kind == 0) platform_trip = cause;
    if (kind == 1) bus = 15;
    if (kind == 2) injected.ia = 124;
    if (kind == 3) bad_encoder = true;
    if (kind == 4) {
        plant();
        axis_fast_control();
        enabled = false;
        platform_trip = cause;
        axis_fast_feedback();
    } else fast(1);
    CHECK(!enabled);
    fast(PERIOD-1-offset);
    sys_loop();
    // A deadline trip immediately after the final dispatch is first seen next period.
    if (kind == 4 && offset == PERIOD-1) { fast(PERIOD); sys_loop(); }
    uint8_t data[4];
    CHECK(OD_read(0x2117,data) == CS_R_ACK_4 && data[0] == cause);
    CHECK(axis_cmd.state == AXIS_IDLE && !axis_fb.pwm_enabled && !enabled);
    CHECK(axis_fb.fault_latched & AXIS_FAULT_BIT(cause));
    CHECK(sys_fault_status.trips == 1 && sys_fault_status.last_trip.fault == cause);
}

static void write_float(uint16_t index, float value)
{
    uint8_t data[4];
    memcpy(data,&value,4);
    CHECK(od_write(index,data,4) == CS_W_ACK);
}

static void pll(void)
{
    const int turns[] = {0,1,-1,12,-12,13,-13,25,-25,51,-51};
    int previous = 0;
    for (unsigned k=0; k<sizeof turns/sizeof turns[0]; ++k) {
        const int n = abs(turns[k]-previous)*120;
        for (int i=1; i<=n; ++i) {
            theta = 16.f * AXIS_TWO_PI_F * (previous + (turns[k]-previous)*((float)i/n));
            sim_step(1);
        }
        previous = turns[k];
        sim_step(130);
        const float pos = axis_fb.position_rad;
        const uint16_t angle = axis_encoder_output.theta_e;
        CHECK(fabsf(pos-turns[k]*AXIS_TWO_PI_F/24) < .001f);
        write_float(0x2252, (k&1) ? 100.f : 120.f);
        sim_step(4);
        CHECK(pos == axis_fb.position_rad && angle == axis_encoder_output.theta_e);
        CHECK(sys_fb.calibrated && !sys_errors().latched && !starts);
    }
    // Re-tune while already moving. No zero-speed transient or loss of accumulated turns.
    for (unsigned i=0; i<1200; ++i) { theta += .03f; fast(1); if (i%20 == 19) sys_loop(); }
    const float speed = axis_encoder_output.speed_rad_s;
    CHECK(speed > .5f);
    write_float(0x2252,300.f);
    theta += .03f;
    fast(1);
    CHECK(fabsf(axis_encoder_output.speed_rad_s-speed) < .05f && axis_encoder_output.position_rad < -10);
    sim_step(200);
    for (unsigned order=0; order<2; ++order) {
        const float ratio = order ? 24.f : 30.f;
        if (!order) write_float(0x2252,120);
        write_float(0x2251,ratio);
        if (order) write_float(0x2252,150);
        sim_step(5);
        CHECK(!sys_fb.calibrated && !starts);
        CHECK(fabsf(axis_fb.position_rad - (theta/16.f+50.f*AXIS_TWO_PI_F)/ratio) < .001f);
    }
    puts("PASS PLL retune, bidirectional multi-turn and moving shaft, combined geometry refresh");
}

static void gain(unsigned bandwidth)
{
    write_float(0x2252,(float)bandwidth);
    sim_step(8);
    theta = 16.f*AXIS_TWO_PI_F*100/65536.f;
    fast(1);
    const float z = AXIS_TWO_PI_F*bandwidth*(1.f/AXIS_FAST_HZ)*1.553774f;
    const float g = 1.f/(1+.5f*z);
    const float expected = (z*z*g*g)*100*(AXIS_TWO_PI_F/65536.f)/24*AXIS_FAST_HZ;
    CHECK(fabsf(axis_encoder_output.speed_rad_s-expected) < .0001f && !starts);
}

int main(int argc, char **argv)
{
    CHECK(argc >= 2);
    sim_init();
    if (!strcmp(argv[1],"gaps")) gaps();
    else if (!strcmp(argv[1],"preempt")) preempt_reader();
    else if (!strcmp(argv[1],"pll")) pll();
    else if (argc == 3 && !strcmp(argv[1],"gain")) gain(atoi(argv[2]));
    else if (argc == 4 && !strcmp(argv[1],"result")) result(atoi(argv[2]),argv[3]);
    else if (argc == 4 && !strcmp(argv[1],"fault")) fault_at(atoi(argv[2]),atoi(argv[3]));
    else return 2;
    return 0;
}
