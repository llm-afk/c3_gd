#include "axis.h"
#include "axis_sampling.h"
#include "sys_fault.h"
#include "sys_led.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef CHECK
#define CHECK(expr) do { if (!(expr)) { fprintf(stderr, "line %d: %s state=%d fault=%d task=%d status=%d\n", \
    __LINE__, #expr, axis_fb.state, axis_fb.fault, axis_fb.task, axis_fb.task_status); exit(1); } } while (0)
#endif

static axis_cmd_t test_cmd;
static float bus = 30, temp = 23, bias = 0.25f;
static bool enabled, bad_encoder, stuck, simulate, locked;
static unsigned starts, writes, off_writes;
static float theta, omega, id, iq;
static axis_pwm_duty_t duty, preload;
static const float dt = 0.00005f;
static void set(bool on)
{
    if (on) {
        CHECK(!enabled && off_writes >= 2);
        ++starts;
    } else {
        off_writes = 0;
        id = iq = omega = 0;
    }
    enabled = on && !stuck;
}
static bool pwm(void) { return enabled; }
static void write_pwm(const axis_pwm_duty_t *p)
{
    CHECK(p->duty_a >= 0 && p->duty_a <= 1 && p->duty_b >= 0 &&
          p->duty_b <= 1 && p->duty_c >= 0 && p->duty_c <= 1);
    if (!enabled) {
        CHECK(p->duty_a == 0.5f && p->duty_b == 0.5f && p->duty_c == 0.5f);
        ++off_writes;
    }
    duty = preload;
    preload = *p;
    ++writes;
}
static float vbus(void) { return bus; }
// Simulate a priority-zero ADC interrupt while the slow task prepares the next slot.
static bool interrupt_publish;
static float interrupt_expected_iq;
static float temperature(void)
{
    if (interrupt_publish) {
        interrupt_publish = false;
        axis_fast_loop();
        CHECK(axis_current_cmd.iq == interrupt_expected_iq);
    }
    return temp;
}
static float driver_delta;
static float driver_temperature(void) { return temp + driver_delta; }
static int startup_test;
static unsigned sample_index;

#ifdef GD_CONSOLE
static int simulate_ab;
static unsigned simulated_poles=10;
static float simulated_max_w;
static int64_t test_angle;
static uint16_t prev_cmd;
#endif
static void enc(axis_encoder_fb_t *f)
{
    if (startup_test) {
        // 取自实机首对有效码及 1/2/4 ms 的原码。最初的 CRC 全部正常。
        const unsigned i = sample_index++;
        *f = (axis_encoder_fb_t){22928,31974,true,true};
        if (i < 20) *f = (axis_encoder_fb_t){18428,28075,true,true};
        else if (i < 40) *f = (axis_encoder_fb_t){22149,31366,true,true};
        else if (i < 80) *f = (axis_encoder_fb_t){22799,31886,true,true};
        if (startup_test == 2 && i > 750) f->sec_raw += 2621;
        if (startup_test == 3) f->sec_valid = false;
        return;
    }
    // 模拟主轴反向、副轴正向，原始码跨过 0。
    const float count = theta * 65536.0f / (16 * AXIS_TWO_PI_F);
    *f = (axis_encoder_fb_t){(uint16_t)(1000 - lroundf(count)),
        (uint16_t)(65000 + lroundf(count * 24.0f / 25)), !bad_encoder, true};
#ifdef GD_CONSOLE
    f->pri_valid=false;f->pair.secondary_fresh=1;
    f->pair.a=123; f->pair.b=456; f->pair.fresh=bad_encoder?0:3;
    if(simulate_ab){
        uint16_t cmd=axis_encoder_calib_output.theta_e;
        test_angle+=(int16_t)(cmd-prev_cmd);
        prev_cmd=cmd;
        simulated_max_w=fmaxf(simulated_max_w,fabsf(axis_encoder_calib_output.omega_e_rad_s));
        f->pair.a=65000-test_angle/simulated_poles;
        f->pair.b=256+test_angle/simulated_poles;
        f->sec_raw=65000+(int)(test_angle*30.0/(simulated_poles*30.25*23));
    }
#endif
}
static axis_phase_current_t injected;
static void current(axis_phase_current_t *f)
{
    const float a = id * cosf(theta) - iq * sinf(theta);
    const float b = id * sinf(theta) + iq * cosf(theta);
    *f = (axis_phase_current_t){a + bias + injected.ia, -0.5f*a + 0.8660254f*b + injected.ib, -0.5f*a - 0.8660254f*b + injected.ic};
}

static axis_fault_t platform_trip;
static axis_fault_t read_break(void) { return platform_trip; }
const axis_ops_t axis_ops = {enc,current,vbus,temperature,driver_temperature,pwm,set,write_pwm,read_break};

// 独立于控制器的电机参数；从 PWM 重建施加电压，不直接回送辨识结果。
static float plant_rs = .052f;
static void plant(void)
{
    if (!enabled) return;
    if (!simulate) return;
    float va = bus * (2*duty.duty_a - duty.duty_b - duty.duty_c) / 3;
    float vb = bus * (duty.duty_b - duty.duty_c) * AXIS_INV_SQRT3_F;
    float ud = va * cosf(theta) + vb * sinf(theta);
    float uq = vb * cosf(theta) - va * sinf(theta);
    float d = id, q = iq;
    id += dt * (ud - plant_rs*d + omega*0.000053f*q) / 0.000042f;
    iq += dt * (uq - plant_rs*q - omega*(0.000042f*d + 0.0056f)) / 0.000053f;
    if (!locked) omega += dt * (3500*iq - 3*omega);
    theta += omega * dt;
}

// 组件级模型在下一次同序号发布时确认结果。完整的仲裁另由 System 测试覆盖。
static bool exchange(const axis_cmd_t *cmd)
{
    const bool fresh = axis_collect();
    axis_publish(cmd, fresh && axis_fb.task_status == AXIS_TASK_PENDING &&
                      axis_fb.task_sequence == cmd->sequence);
    return fresh;
}

static void run(unsigned slow_ticks)
{
    for (unsigned k=0; k<slow_ticks; ++k) {
        exchange(&test_cmd);
        sys_fault_update(sys_fault_read(true), 0);
        for (unsigned i=0;i < AXIS_FAST_HZ / AXIS_SLOW_HZ;i++) {
            plant();
            axis_fast_loop();
        }
    }
}

static void command(axis_state_t state)
{
    test_cmd = (axis_cmd_t){.state=state, .sequence=test_cmd.sequence+1u};
}

static void test_feedback_snapshot(void)
{
    // Let k be the first sample after the priming tick. Its Vq must come from k-2.
    const float prior_vq = axis_current_voltage_v.q;
    const float original_bus = bus;
    axis_fast_loop();
    CHECK(axis_current_cmd.iq == -100 && exchange(&test_cmd));
    const uint32_t tick = axis_fb.fast_tick;
#ifdef C3_THERMAL_MODEL_HEADER
    const uint64_t initial_sum = axis_fb.i2_sum_q14;
#endif

    theta = AXIS_TWO_PI_F / 4;
    id = 1;
    iq = 3;
    axis_fast_loop();
    const uint16_t raw = axis_encoder_fb.pri_raw;
    const float position = axis_encoder_output.position_rad;
    const float joint_speed = axis_encoder_output.speed_rad_s;
    const float speed = axis_encoder_output.omega_e_rad_s;

    // Change both ADC and encoder inputs before and during consumption.
    theta = AXIS_TWO_PI_F / 2;
    id = -1;
    iq = -5;
    bus = 31;
    axis_fast_loop();
    CHECK(axis_encoder_fb.pri_raw != raw && axis_current_measured_a.q < -4.9f);
    interrupt_expected_iq = -100;
    interrupt_publish = true;
    CHECK(exchange(&test_cmd) && !interrupt_publish);
    CHECK(axis_fb.fast_tick == tick + 1 && axis_fb.encoder.pri_raw == raw);
    CHECK(axis_fb.position_rad == position && axis_fb.speed_rad_s == joint_speed);
    CHECK(axis_fb.pwm_enabled && axis_fb.state == AXIS_MIT && axis_fb.sequence == test_cmd.sequence);
    CHECK(axis_fb.vbus_v == original_bus && axis_fb.iq_cmd_a == -100);
    CHECK(fabsf(axis_fb.iq_measured_a - 3) < .001f && fabsf(axis_fb.output_torque_nm - 3) < .001f);
    CHECK(axis_resistance_fb.observe && axis_resistance_fb.iq_ref_a == -100);
    CHECK(fabsf(axis_resistance_fb.current_a.d - 1) < .001f);
    CHECK(fabsf(axis_resistance_fb.current_a.q - 3) < .001f);
#ifdef C3_THERMAL_MODEL_HEADER
    CHECK(fabsf(axis_mean_i2(axis_fb.i2_sum_q14-initial_sum, 1)-10)<.005f);
#endif
    CHECK(axis_resistance_fb.voltage_q_v == prior_vq && axis_resistance_fb.omega_e_rad_s == speed);
    // Without another interrupt, temperatures still refresh but no fast reading may move.
    const float old_temp = temp;
    temp = 31;
    driver_delta = 4;
    CHECK(!exchange(&test_cmd) && !axis_resistance_fb.observe);
    CHECK(axis_fb.motor_c == 31 && axis_fb.driver_c == 35 && !axis_fb.protection.active);
    CHECK(axis_fb.fast_tick == tick + 1 && axis_fb.encoder.pri_raw == raw);
    CHECK(axis_fb.vbus_v == original_bus && axis_fb.iq_cmd_a == -100);
    CHECK(fabsf(axis_fb.iq_measured_a - 3) < .001f && fabsf(axis_fb.output_torque_nm - 3) < .001f);
    temp = old_temp;
    driver_delta = 0;
    bus = original_bus;
    id = iq = theta = 0;
    puts("PASS coherent feedback, torque and observer through fast ISR preemption");
}

static void idle(void)
{
    command(AXIS_IDLE);
    run(4);
    CHECK(!enabled && !axis_fb.pwm_enabled && axis_fb.state == AXIS_IDLE);
}
static void clear_fault(void)
{
    command(AXIS_IDLE);
    run(4);
    command(AXIS_INIT);
    run(4);
    CHECK(axis_fb.state == AXIS_INIT);
    run(230);
    idle();
}

static sys_led_state_t led;
void sys_led_request_state(sys_led_state_t state) { led = state; }

static void test_protection(void)
{
    CHECK(!axis_fb.winding.valid);
    temp = 150;
    run(10);
    CHECK(axis_fb.fault == AXIS_FAULT_TEMPERATURE && !enabled);
    const unsigned trips = sys_fault_status.trips;
    CHECK(led == SYS_LED_ERR && sys_fault_status.severity == SYS_STOPPED);
    temp = NAN;
    run(6);
#ifdef GD_CONSOLE
    CHECK(axis_fb.fault == AXIS_FAULT_TEMPERATURE && !(axis_fb.fault_latched & (1u<<11)));
#else
    CHECK(axis_fb.fault == AXIS_FAULT_TEMPERATURE && (axis_fb.fault_latched & AXIS_FAULT_BIT(AXIS_FAULT_NTC)));
#endif
    temp = 106;
    run(8);
    command(AXIS_INIT);
    run(6);
    CHECK((axis_fb.state == AXIS_IDLE && axis_fb.fault_latched) && sys_fault_status.trips == trips);
    temp = 25;
    clear_fault();
    CHECK(!axis_fb.fault_latched && sys_fault_status.last_trip.fault == AXIS_FAULT_TEMPERATURE);
    CHECK(led == SYS_LED_OFF && !sys_fault_status.severity);
    sys_fault_update(sys_fault_read(false), 0);
    CHECK(sys_fault_status.severity == SYS_UNCALIBRATED && led == SYS_LED_ERR);
    sys_fault_update(sys_fault_read(true), 0);

    puts("PASS NTC, hysteresis, first cause and LED");
}

static void test_resistance(void)
{
    simulate = locked = true;
    // 锁轴模型提供同极性的 4/9 A 平台，从 test_cmd 驱动整个通路。
    axis_resistance_cfg.winding_ref_ohm = 0.046f;
    axis_resistance_cfg.reference_c = 20.0f;
    axis_resistance_cfg.series_ohm = 0.002f;
    command(AXIS_MIT);
    for (int k = 0; k < 12; ++k) {
        test_cmd.mit.torque_nm = (k % 2 == 0 ? 4 : 9);
        run(66);
        CHECK(enabled);
    }
    const axis_resistance_output_t r = axis_fb.resistance;
    printf("Online R=%g T=%g candidates=%u\n", r.effective_ohm, axis_fb.winding.winding_c, (unsigned)r.accepted);
    CHECK(r.valid && axis_fb.winding.valid && r.accepted >= 5);
    CHECK(fabsf(r.effective_ohm - 0.052f) < 0.0005f);
    CHECK(fabsf(axis_fb.winding.winding_c - (254.5f * 0.05f / 0.046f - 234.5f)) < 2);
    idle();
    run(5010);
    CHECK(!axis_fb.resistance.valid && !axis_fb.winding.valid);
    CHECK(axis_fb.resistance.effective_ohm == r.effective_ohm);

    axis_resistance_cfg.winding_ref_ohm = 0;
    command(AXIS_MIT);
    for (int k=0; k<12; ++k) {
        test_cmd.mit.torque_nm = (k % 2 == 0 ? -4 : -9);
        run(66);
    }
    CHECK(axis_fb.resistance.valid && axis_fb.winding.valid);
    CHECK(fabsf(axis_fb.winding.winding_c -
        (259.5f*.05f/(axis_current_cfg.resistance_ohm-.002f)-234.5f)) < 3);
    idle();
    puts("PASS locked-rotor model, online R, copper conversion, stale and uncalibrated");
}

static void test_arbitration(void)
{
    unsigned before = starts;
    idle();
    command(AXIS_ENCODER_CALIB);
    run(6);
    CHECK(enabled && axis_fb.task == AXIS_TASK_ENCODER_CALIB);
    command(AXIS_IDLE);
    test_cmd.zero = true;
    run(6);
    CHECK(!enabled && axis_fb.task_status == AXIS_TASK_INTERRUPTED);
    CHECK(!axis_encoder_calib_cmd.run && !axis_offline_ident_cmd.run);
    CHECK(!axis_current_cmd.id && !axis_current_cmd.iq && starts == before+1);
    idle();
    test_cmd.state = AXIS_MIT; // same sequence cannot start
    run(4);
    CHECK(!enabled);
    command(AXIS_MIT);
    run(10);
    CHECK(enabled && axis_fb.state == AXIS_MIT);
    command(AXIS_MIT); // illegal new action without intervening idle
    run(10);
    CHECK(!enabled && axis_fb.state == AXIS_IDLE && starts == before+2);
    idle();

    command(AXIS_OFFLINE_IDENT);
    run(6);
    CHECK(enabled);
    run(2);
    command(AXIS_IDLE);
    run(6);
    CHECK(!enabled && !axis_offline_ident_cmd.run);
    CHECK(axis_fb.task == AXIS_TASK_OFFLINE_IDENT && axis_fb.task_status == AXIS_TASK_INTERRUPTED);
    idle();

    // 故障期间保持控制指令，清除请求不得被缓存到之后的失能边沿。
    command(AXIS_MIT);
    run(4);
    CHECK(enabled);
    bad_encoder = true;
    run(6);
    CHECK(!enabled && axis_fb.fault == AXIS_FAULT_ENCODER);
    command(AXIS_INIT);
    run(2);
    bad_encoder = false;
    run(6);
    command(AXIS_IDLE);
    run(6);
    CHECK(!enabled && (axis_fb.state == AXIS_IDLE && axis_fb.fault_latched));
    CHECK(!axis_fb.fault_active && axis_fb.fault_latched == AXIS_FAULT_BIT(AXIS_FAULT_ENCODER));
    clear_fault();
    CHECK(!axis_fb.fault && !axis_fb.fault_latched && starts == before+4);
    puts("PASS request collision, mode handoff, sequence gating and explicit rearm");
}

static void test_reset_required(axis_fault_t reason)
{
    if (reason == AXIS_FAULT_CONFIG) axis_current_cfg.current_limit_a = 101;
    command(AXIS_MIT);
    run(5);
    if (reason == AXIS_FAULT_CONFIG) {
        CHECK(!enabled && !starts);
        axis_current_cfg.current_limit_a = 50;
    } else {
        CHECK(enabled);
        platform_trip = reason;
        run(5);
        platform_trip = AXIS_FAULT_NONE;
    }
    CHECK(!enabled && axis_fb.fault == reason && sys_fault_status.last_trip.fault == reason);
    command(AXIS_INIT);
    run(230);
    CHECK((axis_fb.state == AXIS_IDLE && axis_fb.fault_latched) && sys_fault_status.severity == SYS_RESET_REQUIRED);
    CHECK(axis_fb.fault_active & AXIS_FAULT_BIT(reason));
    command(AXIS_MIT);
    run(15);
    CHECK(!enabled && axis_fb.fault == reason);
    printf("PASS reset required: fault %u resists clear and restart\n", (unsigned)reason);
}

static void test_sampling(void)
{
    for (unsigned n = 0; n < 4096; ++n) {
        float d[6];
        for (unsigned j = 0; j < 6; ++j) d[j] = ((n >> (2*j)) & 3) * .25f;
        axis_pwm_duty_t prev = {d[0],d[1],d[2]}, next = {d[3],d[4],d[5]};
        axis_rebuild_t p = axis_next_rebuild(prev, next);
        float margin = fminf(1-d[p], 1-d[p+3]);
        for (unsigned j = 0; j < 3; ++j)
            CHECK(margin <= fminf(1-d[j], 1-d[j+3]));
        axis_phase_current_t i = {p == REBUILD_A ? 99 : 1,
                                  p == REBUILD_B ? 99 : -4,
                                  p == REBUILD_C ? 99 : 3};
        axis_reconstruct(&i, p);
        CHECK(i.ia == 1 && i.ib == -4 && i.ic == 3);
    }
}

int main(int argc, char **argv)
{
    test_sampling();
    const axis_torque_cfg_t linear = axis_torque_cfg;
    CHECK(axis_torque_valid());
    for (int i=-240; i<=240; ++i) {
        const float iq = i * .5f;
        CHECK(fabsf(axis_torque_from_iq(iq)-iq)<.0001f);
        CHECK(fabsf(axis_torque_to_iq(iq,120)-iq)<.0001f);
    }
    axis_torque_cfg.points[1].torque_nm=20;
    CHECK(axis_torque_from_iq(-5)==-10 && axis_torque_to_iq(10,10)==5);
    CHECK(axis_torque_to_iq(-6,.5f)==-.5f);
    CHECK(axis_torque_to_iq(axis_torque_from_iq(30),50)==30);
    axis_torque_cfg.points[1].torque_nm=0;
    CHECK(!axis_torque_valid() && !axis_config_valid());
    axis_torque_cfg = linear;
    puts("PASS bidirectional torque LUT, nonuniform nodes, limits and invalid table");
    axis_encoder_cfg.electrical_zero = (uint16_t)-1000;
    if (argc == 2 && !strcmp(argv[1], "limits")) {
        bus = 20;
        run(230);
        CHECK(!enabled && !starts && axis_fb.fault == AXIS_FAULT_UNDERVOLTAGE);
        bus = 48;
        clear_fault();
        const float bad[] = {20,70,19,71,NAN};
        for (unsigned i=0; i<sizeof bad/sizeof *bad; ++i) {
            command(AXIS_MIT);
            bus = 20.1f;
            run(5);
            CHECK(enabled);
            bus = 69.9f;
            run(3);
            CHECK(enabled);
            bus = bad[i];
            run(3);
            const axis_fault_t cause = !isfinite(bus) ? AXIS_FAULT_ADC_INIT :
                bus <= 20 ? AXIS_FAULT_UNDERVOLTAGE : AXIS_FAULT_OVERVOLTAGE;
            CHECK(!enabled && axis_fb.fault == cause);
            CHECK(axis_fb.fault_active == AXIS_FAULT_BIT(cause));
            bus = 48;
            clear_fault();
        }
        axis_protection_cfg.vbus_low_v = 24;
        axis_protection_cfg.vbus_high_v = 60;
        for (int k=0; k<2; ++k) {
            command(AXIS_MIT);
            bus = 24.1f;
            run(5);
            CHECK(enabled);
            bus = 59.9f;
            run(3);
            CHECK(enabled);
            bus = k ? 60 : 24;
            run(3);
            CHECK(!enabled && axis_fb.fault == (k ? AXIS_FAULT_OVERVOLTAGE : AXIS_FAULT_UNDERVOLTAGE));
            bus = 48;
            clear_fault();
        }
        float *phase[] = {&injected.ia, &injected.ib, &injected.ic};
        for (unsigned i=0; i<3; ++i) for (int sign=-1; sign<=1; sign+=2) {
            command(AXIS_MIT);
            run(5);
            CHECK(enabled);
            *phase[i] = sign * 119.9f;
            run(3);
            CHECK(enabled);
            *phase[i] = sign * 120.f;
            axis_fast_loop();
            CHECK(!enabled);
            run(3);
            CHECK(axis_fb.fault == AXIS_FAULT_CURRENT);
            *phase[i] = 0;
            clear_fault();
        }
        command(AXIS_MIT);
        test_cmd.mit.torque_nm = 3;
        run(4);
        unsigned seen = 0;
        for (unsigned k = 0; k < 1200; ++k) {
            if (!(k % 20)) exchange(&test_cmd);
            theta = k * .015f;
            const axis_rebuild_t p = axis_next_rebuild(duty, preload);
            seen |= 1u << p;
            *phase[p] = 7;
            axis_fast_loop();
            *phase[p] = 0;
            const axis_phase_current_t i = axis_current_fb.current;
            CHECK(enabled && fabsf(i.ia)+fabsf(i.ib)+fabsf(i.ic) < .001f);
        }
        CHECK(seen == 7);
        injected = (axis_phase_current_t){61,61,61};
        axis_fast_loop();
        CHECK(!enabled);
        puts("PASS 1200 crest-aligned noise injections and reconstructed peak trip");
        puts("PASS startup and running bus limits, six signed phase trips and recovery");
        return 0;
    }
    if (argc == 2 && !strcmp(argv[1], "noise")) {
        bias = .875f;
        run(100);
        CHECK(!enabled && !starts && !axis_offset_stats.samples && axis_fb.state==AXIS_INIT);
        bias = .25f;
        for (unsigned i=0; i<2000; ++i) {
            if (!(i%20)) exchange(&test_cmd);
            injected.ia = (i&1) ? .125f : -.125f;
            injected.ib = -.375f;
            injected.ic = (i&1) ? .5f : -.5f;
            axis_fast_loop();
            CHECK(!enabled && !starts && !axis_offset_stats.samples);
        }
        injected.ia = -.125f;
        injected.ic = -.5f;
        axis_fast_loop();
        CHECK(axis_offset_stats.samples==2000);
        run(3);
        CHECK(!starts && axis_idle(&axis_fb));
        CHECK(fabsf(axis_fb.current_offset.ia-.25f)<1e-5f);
        CHECK(axis_fb.current_offset.ib==-.375f && fabsf(axis_fb.current_offset.ic)<1e-5f);
        CHECK(fabsf(axis_offset_stats.std_a.ia-.125f)<1e-5f);
        CHECK(axis_offset_stats.std_a.ib==0 && fabsf(axis_offset_stats.std_a.ic-.5f)<1e-5f);
        puts("PASS 100 ms settling, 2000 consecutive samples, three means and population deviations");
        return 0;
    }
    if (argc == 2 && !strncmp(argv[1], "offset-", 7)) {
        bias = !strcmp(argv[1], "offset-pos") ? 1.01f :
               !strcmp(argv[1], "offset-neg") ? -1.01f : NAN;
        run(230);
        CHECK(!enabled && !starts && axis_fb.fault == AXIS_FAULT_CURRENT_OFFSET);
        CHECK(axis_fb.fault_latched == AXIS_FAULT_BIT(AXIS_FAULT_CURRENT_OFFSET));
        CHECK(axis_fb.current_offset.ia == 0);
        bias = !strcmp(argv[1], "offset-neg") ? -1.0f : 1.0f;
        clear_fault();
        CHECK(!enabled && !starts && !axis_fb.fault_latched);
        CHECK(axis_fb.current_offset.ia == bias);
        CHECK(fabsf(axis_current_fb.current.ia) < 0.0001f);
        printf("PASS %s, 1 A boundary and offset recovery\n", argv[1]);
        return 0;
    }
    if (argc == 2 && (!strcmp(argv[1], "supply") || !strcmp(argv[1], "ntc") || !strcmp(argv[1], "hot"))) {
        const bool hot = !strcmp(argv[1], "hot");
        const bool supply = !strcmp(argv[1], "supply");
        if (supply) bus = 0;
        else temp = hot ? 150 : NAN;
        run(230);
#ifdef GD_CONSOLE
        if (!hot && !supply) {
            CHECK(!enabled && !starts && !(axis_fb.fault_latched & (1u<<11)));
            return 0;
        }
#endif
        CHECK(!enabled && !starts && axis_fb.fault_latched);
#ifndef GD_CONSOLE
        CHECK(axis_fb.fault == (supply ? AXIS_FAULT_UNDERVOLTAGE : hot ? AXIS_FAULT_TEMPERATURE : AXIS_FAULT_NTC));
#else
        CHECK(axis_fb.fault == (supply ? AXIS_FAULT_UNDERVOLTAGE : AXIS_FAULT_TEMPERATURE));
#endif
        bus = 30;
        temp = 25;
        run(150);
        if (hot) clear_fault();
        if (!hot) {
            CHECK(axis_fb.fault_latched && !axis_fb.fault_active);
            clear_fault();
        }
        CHECK(!enabled && !starts && axis_idle(&axis_fb));
        printf("PASS startup %s, self-check and disabled recovery\n", argv[1]);
        return 0;
    }
    if (argc == 2 && !strncmp(argv[1], "boot-", 5)) {
        startup_test = atoi(argv[1]+5);
        run(230);
        CHECK(!enabled && !starts);
        if (startup_test == 1) {
            CHECK(axis_fb.state == AXIS_IDLE);
            CHECK(fabsf(axis_fb.position_rad - (91150.0f * AXIS_TWO_PI_F / (24 * 65536))) < .00001f);
            CHECK(fabsf(axis_fb.speed_rad_s)<.01f);
        } else {
            CHECK((axis_fb.state == AXIS_IDLE && axis_fb.fault_latched) && axis_fb.fault == AXIS_FAULT_ENCODER);
            startup_test = 1;
            clear_fault();
            CHECK(fabsf(axis_fb.position_rad - (91150.0f * AXIS_TWO_PI_F / (24 * 65536))) < .00001f);
        }
        printf("PASS encoder cold boot %s, settled position and fault recovery\n", argv[1]);
        return 0;
    }
    if (argc == 2) {
        axis_fault_t reason = AXIS_FAULT_NONE;
        if (!strcmp(argv[1], "config")) reason = AXIS_FAULT_CONFIG;
        if (!strcmp(argv[1], "dma")) reason = AXIS_FAULT_PWM_DMA;
        if (!strcmp(argv[1], "deadline")) reason = AXIS_FAULT_PWM_DEADLINE;
        if (!strcmp(argv[1], "window")) reason = AXIS_FAULT_PWM_WINDOW;
        CHECK(reason != AXIS_FAULT_NONE);
        run(230);
        idle();
        test_reset_required(reason);
        return 0;
    }
    command(AXIS_MIT);
    run(230);
    CHECK(!starts && !enabled && axis_fb.state == AXIS_IDLE);
    CHECK(fabsf(axis_fb.kt_nm_a - 1.0f) < 0.00001f);
    CHECK(axis_fb.current_offset.ia == bias);
    idle();
    command(AXIS_MIT);
    test_cmd.mit.position_rad = axis_fb.position_rad + 1;
    test_cmd.mit.kp = 1.0f;
    test_cmd.mit.kd = 0.5f;
    test_cmd.mit.speed_rad_s = 2;
    test_cmd.mit.torque_nm = 1.0f;
    run(12);
    CHECK(enabled && axis_fb.state == AXIS_MIT && fabsf(axis_fb.iq_cmd_a - 3) < 0.001f);
    axis_cfg.mit_limit_nm = 2;
    run(3);
    CHECK(enabled && fabsf(axis_fb.iq_cmd_a - 2) < .001f);
    test_cmd.mit.torque_nm = -10;
    run(3);
    CHECK(enabled && fabsf(axis_fb.iq_cmd_a + 2) < .001f);
    axis_cfg.mit_limit_nm = 100;
    test_cmd.mit = (axis_mit_cmd_t){.torque_nm=30};
    run(75);
    CHECK(fabsf(axis_fb.iq_cmd_a - 30) < .001f);
    test_cmd.mit.torque_nm = 999;
    interrupt_expected_iq = 30;
    interrupt_publish = true;
    run(2);
    CHECK(!interrupt_publish);
    CHECK(axis_current_cfg.current_limit_a == 100 && axis_fb.iq_cmd_a == 100);
    test_cmd.mit.torque_nm = -999;
    CHECK(exchange(&test_cmd));
    test_feedback_snapshot();
    test_cmd.mit = (axis_mit_cmd_t){0};
    run(250);
    CHECK(axis_fb.state == AXIS_MIT && starts == 1 && fabsf(axis_fb.iq_cmd_a) < 0.001f);
    idle();
    command(AXIS_MIT);
    run(5);
    CHECK(enabled);
    command(AXIS_IDLE);
    run(4);
    CHECK(!enabled && starts == 2);
    idle();
    puts("PASS boot, arming, MIT, Kt, limits, target reset, timeout");
    test_arbitration();

    axis_encoder_cfg.table.length=64;
    axis_encoder_cfg.table.error_q6[13]=123;
    const axis_encoder_table_t saved_table=axis_encoder_cfg.table;
    command(AXIS_ENCODER_CALIB);
    run(8);
    CHECK(enabled && axis_fb.task_status == AXIS_TASK_RUNNING);
    run(3);
    command(AXIS_IDLE);
    run(4);
    CHECK(!enabled && axis_fb.task_status == AXIS_TASK_INTERRUPTED);
    idle();
    command(AXIS_ENCODER_CALIB);
    run(4500);
    CHECK(!enabled && axis_fb.task_status == AXIS_TASK_FAILED);
    CHECK(axis_encoder_calib_output.error == AXIS_CALIB_TRAVEL_ERROR);
    CHECK(!memcmp(&saved_table,&axis_encoder_cfg.table,sizeof saved_table));
    idle();
    unsigned before = starts;
    command(AXIS_ENCODER_CALIB);
    for (unsigned k=0;k<16500;k++) {
        run(1);
        if (enabled) {
            const float target = axis_encoder_calib_output.theta_e * (AXIS_TWO_PI_F / 65536.0f);
            theta += remainderf(target - theta, AXIS_TWO_PI_F);
        }
    }
    CHECK(!enabled && starts == before+1 && axis_fb.task_status == AXIS_TASK_SUCCESS);
    CHECK(axis_encoder_calib_output.result.pri_reverse && !axis_encoder_cfg.sec_reverse);
    CHECK(axis_encoder_cfg.table.length==64 && axis_encoder_cfg.table.error_q6[13]!=123);
    CHECK(!memcmp(&axis_encoder_cfg.table,&axis_encoder_calib_output.result.table,sizeof saved_table));
    CHECK(axis_encoder_calib_output.result.electrical_zero == (uint16_t)-1000);
    idle();
    puts("PASS cancel, stalled rotor, one-shot, wrap, direction, electrical zero");

    simulate = true;
    command(AXIS_OFFLINE_IDENT);
    // 复现刚校准后的对齐摆动。在最初 20 ms 施加短促的机械扰动。
    run(10);
    for (unsigned k=0; k<30; ++k) {
        omega = k < 15 ? 48 : -48;
        run(1);
    }
    omega = 0;
    run(24000);
    CHECK(axis_offline_ident_output.error == AXIS_IDENT_OK);
    axis_offline_ident_result_t r = axis_offline_ident_output.result;
    printf("Model estimates R=%g Ld=%g Lq=%g flux=%g\n", r.resistance_ohm, r.ld_h, r.lq_h, r.flux_wb);
    CHECK(!enabled && axis_fb.task_status == AXIS_TASK_SUCCESS);
    CHECK(fabsf(r.resistance_ohm/0.052f - 1) < 0.02f);
    CHECK(fabsf(r.ld_h/0.000042f - 1) < 0.08f && fabsf(r.lq_h/0.000053f - 1) < 0.08f);
    CHECK(fabsf(r.flux_wb/0.0056f - 1) < 0.05f);
    idle();
    locked = true;
    command(AXIS_OFFLINE_IDENT);
    run(1900);
    CHECK(!enabled && axis_fb.task_status == AXIS_TASK_FAILED);
    simulate = false;
    CHECK(axis_offline_ident_output.error == AXIS_IDENT_NO_SPEED);
    idle();
    command(AXIS_OFFLINE_IDENT);
    run(6);
    for (unsigned k=0; k<800; ++k) {
        theta += 0.011f; // 持续 22 电 rad/s，始终不满足静置条件
        run(1);
    }
    CHECK(!enabled && axis_fb.task_status == AXIS_TASK_FAILED);
    CHECK(axis_offline_ident_output.error == AXIS_IDENT_MOTION);
    idle();
    puts("PASS offline identification and missing back EMF");

    command(AXIS_MIT);
    test_cmd.mit = (axis_mit_cmd_t){0};
    run(4);
    enabled = false;
    run(4);
    CHECK(axis_fb.fault == AXIS_FAULT_PWM_STATE);
    clear_fault();
    command(AXIS_MIT);
    run(5);
    bias = 110;
    run(4);
    CHECK(enabled && !axis_fb.fault_latched);
    bias = NAN;
    run(4);
    CHECK(!enabled && axis_fb.fault == AXIS_FAULT_CURRENT);
    bias = 0.25f;
    command(AXIS_IDLE);
    run(150);
    CHECK(!enabled && axis_fb.fault == AXIS_FAULT_CURRENT && axis_fb.fault_latched);
    clear_fault();
    command(AXIS_MIT);
    test_cmd.mit.kp = NAN;
    run(5);
    CHECK(!enabled && axis_fb.fault == AXIS_FAULT_COMMAND);
    clear_fault();
    bus = 0;
    command(AXIS_MIT);
    test_cmd.mit = (axis_mit_cmd_t){0};
    run(4);
    CHECK(!enabled && axis_fb.fault == AXIS_FAULT_UNDERVOLTAGE);
    command(AXIS_INIT);
    run(5);
    CHECK((axis_fb.state == AXIS_IDLE && axis_fb.fault_latched) && !enabled);
    bus = 30;
    clear_fault();
    command(AXIS_OFFLINE_IDENT);
    run(6);
    bad_encoder = true;
    run(4);
    CHECK(!enabled && axis_fb.task_status == AXIS_TASK_FAILED && axis_fb.fault == AXIS_FAULT_ENCODER);
    bad_encoder = false;
    clear_fault();
    command(AXIS_MIT);
    run(4);
    exchange(&test_cmd);
    for (unsigned k=0; k<AXIS_FAST_HZ/100u; ++k) axis_fast_loop();
    CHECK(enabled);
    axis_fast_loop();
    CHECK(!enabled);
    run(4);
    CHECK(!enabled && axis_fb.fault == AXIS_FAULT_TIMEOUT);
    clear_fault();
    stuck = true;
    command(AXIS_MIT);
    test_cmd.mit = (axis_mit_cmd_t){0};
    run(5);
    CHECK(!enabled && axis_fb.fault == AXIS_FAULT_PWM_STATE);
    stuck = false;
    clear_fault();
    puts("PASS command, bus, encoder, missing heartbeat, PWM faults and recovery");
    test_protection();
    test_resistance();
    idle();
    command(AXIS_IDLE);
    test_cmd.zero = true;
    run(4);
    CHECK(!enabled && axis_fb.state == AXIS_IDLE && axis_fb.task_status == AXIS_TASK_SUCCESS);
    const uint16_t zero = axis_encoder_cfg.pri_zero;
    const uint32_t stamp = axis_fb.fast_tick;
    theta += .1f;
    run(100);
    CHECK(axis_fb.fast_tick - stamp == 100u * (AXIS_FAST_HZ / AXIS_SLOW_HZ));
    CHECK(!enabled && axis_encoder_cfg.pri_zero == zero && axis_fb.task_sequence == test_cmd.sequence);
    idle();
    puts("PASS independent zero, stable sequence, 20:1 timing and 10 ms watchdog");
    test_reset_required(AXIS_FAULT_BREAK);
    return 0;
}
