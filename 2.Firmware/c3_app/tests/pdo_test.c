// 复用三相电机模型，模拟器与实机链接相同的 PDO 和 Axis 代码。
#define main axis_regression
#include "axis_test.c"
#undef main
#include "host_pdo.h"
#include "od.h"
#include "sys_control.h"
extern axis_cmd_t axis_cmd; // 测试专用，正式接口不暴露可写命令。

static inline uint16_t test_word(void)
{
    uint8_t data[4];
    CHECK(OD_read(OD_STATUS, data)==CS_R_ACK_2);
    return data[0] | ((uint16_t)data[1]<<8);
}
#include "sys_params.h"
#include "sys_update.h"
#include <string.h>

volatile sys_params_status_t sys_params_status;
static bool busy;
bool sys_params_poll(bool fresh)
{
    sys_update_tick();
    if (sys_update_queued()) sys_update_work(fresh && !enabled && !busy);
    return busy || sys_update_state() != UPDATE_IDLE;
}
bool sys_params_request_all(void)
{
    if (busy || enabled) return false;
    sys_params_status.saved = (1u << PARAM_COUNT) - 1u;
    return true;
}
bool sys_params_busy(void) { return busy || sys_update_state() != UPDATE_IDLE; }
bool sys_params_idle_confirmed(void)
{
    return sys_idle_confirmed();
}
bool sys_params_request_save(size_t index)
{
    if (busy || enabled || index>=PARAM_COUNT) return false;
    sys_params_status.saved=1u<<index;
    return true;
}

bool sys_params_request_field(const sys_field_t *field)
{
    return field && sys_params_request_save(field->group);
}

#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API
#endif

API void sim_step(unsigned n)
{
    for (unsigned k=0; k<n; ++k) {
        sys_loop();
        for (unsigned i = 0; i < AXIS_FAST_HZ / AXIS_SLOW_HZ; ++i) {
            plant();
            axis_fast_loop();
        }

        if (enabled && axis_fb.state==AXIS_ENCODER_CALIB) {
            const float target=axis_encoder_calib_output.theta_e*(AXIS_TWO_PI_F/65536.0f);
            theta+=remainderf(target-theta,AXIS_TWO_PI_F);
            omega=0;
        }
    }
}

API void sim_init(void)
{
    axis_encoder_cfg.electrical_zero=(uint16_t)-1000;
    axis_encoder_cfg.pri_zero=(uint16_t)-1000;
    axis_encoder_cfg.sec_zero=65000;
    sys_fb.calibrated=true; // known encoder alignment in this model
    simulate=true;
    sim_step(230);
}

API int sim_frame(uint16_t id, const uint8_t *bytes, unsigned n, uint8_t *reply)
{
    if (id==0x601 && n==8) {
        memcpy(reply,bytes,8);
        od_exchange(reply);
        if (reply[0]==CS_W_ACK) sim_step(2);
        return 8;
    }
    if (n!=16 && n!=20) return 0;
    com_can_frame_t f={.can_id=id,.dlc=canfd_len_to_dlc(n)};
    memcpy(f.data,bytes,n);
    if (!host_pdo_exchange(&f,1)) return 0;
    CHECK(f.can_id==0x191);
    const int length=canfd_dlc_to_len(f.dlc);
    CHECK(length==20);
    uint32_t errors;
    memcpy(&errors,f.data+16,4);
    CHECK(errors==(sys_error_bits(sys_errors())));
    memcpy(reply,f.data,length);
    return length;
}

#ifndef PDO_SIM
static uint8_t data[20], reply[64];
static void send_action(uint16_t action)
{
    if (action) {
        uint8_t command[8]={CS_W_2,2,0x20,0,action};
        CHECK(sim_frame(0x601,command,8,reply)==8 && reply[0]==CS_W_ACK);
    }
    sim_step(10);
    CHECK(sim_frame(0x101,data,16,reply)==20);
}

static void check_dual_ntc(void)
{
    const float ambient = temp;
    for (unsigned motor_first=0; motor_first<2; ++motor_first) {
        send_action(SYS_ENABLE);
        CHECK(enabled && axis_fb.state==AXIS_MIT);
        temp=150;
        driver_delta=100-temp;
        sim_step(1);
        CHECK(!enabled);
        send_action(0);
        uint32_t errors;
        memcpy(&errors,reply+16,sizeof errors);
        CHECK(errors==AXIS_NTC_TRIP_MASK && sys_fb.phase==SYS_FAULT);
        CHECK(axis_fb.fault_active==errors && axis_fb.fault_latched==errors);
        const unsigned before=starts;

        // One sensor reaches its release threshold, the other is just above it.
        temp=motor_first ? 105 : 105.1f;
        driver_delta=(motor_first ? 70.1f : 70)-temp;
        sim_step(250);
        const uint32_t remaining=AXIS_FAULT_BIT(motor_first ? AXIS_FAULT_DRIVER_TEMP : AXIS_FAULT_TEMPERATURE);
        CHECK(axis_fb.fault_active==remaining && axis_fb.fault_latched==AXIS_NTC_TRIP_MASK);
        CHECK(!enabled && !sys_action_ready(SYS_ENABLE) && !sys_action_ready(SYS_CLEAR));
        uint8_t snapshot[OD_STATUS_BYTES];
        od_pack_status(snapshot);
        CHECK(!snapshot[7] && !memcmp(snapshot+20,&remaining,4) && !memcmp(snapshot+24,&errors,4));

        temp=105;
        driver_delta=70-temp;
        sim_step(230);
        CHECK(!enabled && starts==before && sys_fb.phase==SYS_READY && axis_idle(&axis_fb));
        CHECK(!axis_fb.fault_active && !axis_fb.fault_latched);
        temp=ambient;
        driver_delta=0;
        sim_step(5);
    }
    puts("PASS simultaneous motor/driver NTC trip, both cooling orders, PDO flags and no auto-enable");
}

static void check_winding_trip(bool hold)
{
    const float nominal = axis_current_cfg.resistance_ohm;
    locked = true;
    omega = 0;
    id = iq = 0;
    plant_rs = nominal;
    send_action(SYS_ENABLE);
    for (int k=0; k<24 && enabled; ++k) {
        if (k == 12) {
            CHECK(axis_fb.winding.valid && fabsf(axis_fb.winding.winding_c-25)<4);
            plant_rs = 1.6f * nominal;
        }
        const float target[4]={0,0,hold ? 20 : (k%2 ? 9 : 4),0};
        CHECK(sim_frame(0x101,(const uint8_t *)target,16,reply)==20);
        sim_step(66);
    }
    CHECK(axis_fb.winding.valid && axis_fb.winding.winding_c >= 150);
#if AXIS_WINDING_TRIP_ENABLED
    const uint32_t bit=AXIS_FAULT_BIT(AXIS_FAULT_WINDING_TEMP);
    CHECK(!enabled && axis_fb.fault_latched==bit && axis_fb.winding.winding_c>=150);
    CHECK(!sys_action_ready(SYS_CLEAR) && !sys_action_ready(SYS_ENABLE));
    send_action(0);
    CHECK(!memcmp(reply+16,&bit,4));
    sim_step(5250);
    CHECK(!enabled && !axis_fb.winding.valid && !axis_fb.fault_active);
    CHECK(axis_fb.fault_latched==bit && !sys_action_ready(SYS_ENABLE));
#else
    CHECK(enabled && !axis_fb.fault_active && !axis_fb.fault_latched);
    printf("PASS locked plant hold=%d: %.2f C estimate, no winding trip\n", hold, axis_fb.winding.winding_c);
    send_action(SYS_DISABLE);
    sim_step(5250);
    CHECK(!enabled && !axis_fb.winding.valid && !axis_fb.fault_latched);
#endif
    plant_rs=.052f;
    locked=false;
    id=iq=0;
#if AXIS_WINDING_TRIP_ENABLED
    send_action(SYS_CLEAR);
#endif
    sim_step(230);
    CHECK(!enabled && !axis_fb.fault_latched && sys_fb.phase==SYS_READY);
}

static void check_dictionary(void)
{
    uint8_t bytes[4];
    unsigned configs = 0;
    for (size_t i = 0; i < ODObjsCount; ++i) {
        const OD_entry_t *e = &ODList[i];
        CHECK(!i || ODList[i-1].index < e->index);
        CHECK(e->datasize==1 || e->datasize==2 || e->datasize==4);
        CHECK(e->obj || e->update_func);
        CHECK(!!(e->attribute & ATTR_RAM) != !!(e->attribute & ATTR_PARAM));
        if (e->attribute & ATTR_PARAM) {
            ++configs;
            CHECK(sys_field_find(e->obj,e->datasize));
        }
        const uint8_t cs = OD_read(e->index,bytes);
        uint8_t frame[8]={CS_R, e->index & 255, e->index >> 8};
        od_exchange(frame);
        CHECK(frame[0]==cs && !memcmp(frame+4,bytes,4));
        frame[0]=CS_R;
        frame[3]=1;
        od_exchange(frame);
        CHECK(frame[0]==CS_ERR);
        frame[3]=0;
        frame[0]=e->datasize==1 ? CS_W_2 : CS_W_1;
        od_exchange(frame);
        CHECK(frame[0]==CS_ERR);
        if (!(e->attribute & ATTR_W)) {
            frame[0]=e->datasize==1 ? CS_W_1 : e->datasize==2 ? CS_W_2 : CS_W_4;
            od_exchange(frame);
            CHECK(frame[0]==CS_ERR);
        }
        if (!(e->attribute & ATTR_R)) CHECK(cs==CS_ERR);
        else if (e->obj) {
            CHECK(cs==(e->datasize==1 ? CS_R_ACK_1 : e->datasize==2 ? CS_R_ACK_2 : CS_R_ACK_4));
            CHECK(!memcmp(bytes,e->obj,e->datasize));
        }
        for (unsigned j=e->datasize; j<4; ++j) CHECK(!bytes[j]);
        if (!(e->attribute & ATTR_W)) CHECK(od_write(e->index,bytes,e->datasize)==CS_ERR);
        CHECK(od_write(e->index,bytes,e->datasize==1 ? 2 : 1)==CS_ERR);
    }
    uint8_t legacy[8]={0x40,0,0x20,0,0xff,0xff,0xff,0xff};
    od_exchange(legacy);
    CHECK(!memcmp(legacy,(uint8_t[]){0x4b,0,0x20,0,0,0,0,0},8));
    printf("OD %u cfg %u fields %u\n",(unsigned)ODObjsCount,configs,(unsigned)sys_field_count);
    CHECK(ODObjsCount==67 && configs==38 && sys_field_count==47);
    for (size_t i=0; i<sys_field_count; ++i) {
        const sys_field_t *f=&sys_fields[i];
        for (size_t j=0; j<i; ++j) {
            CHECK(strcmp(sys_fields[j].key,f->key));
            CHECK(sys_fields[j].ram!=f->ram);
        }
        unsigned bindings=0;
        for (size_t j=0; j<ODObjsCount; ++j)
            if (ODList[j].obj==f->ram && (ODList[j].attribute & ATTR_PARAM)) ++bindings;
        CHECK(bindings<=1 && (f->size<=4 || !bindings));
    }
    CHECK(OD_read(0,bytes)==CS_ERR && OD_read(0x2107,bytes)==CS_ERR && OD_read(0xffff,bytes)==CS_ERR);
    const uint16_t removed[] = {
        0x2112,0x2120,0x2213,0x2221,0x2222,0x2223,0x2224,0x2225,0x2231,0x2278,0x2500,0x2509,0x250a,0x250b,0x250c,0x250d,0x2517,0x2520,0x2530
    };
    const uint8_t ops[] = {CS_R, CS_W_1, CS_W_2, CS_W_4};
    for (size_t i=0; i<sizeof removed/sizeof removed[0]; ++i) {
        CHECK(OD_read(removed[i],bytes)==CS_ERR);
        for (size_t k=0;k<sizeof ops;++k) {
            uint8_t frame[8]={ops[k],removed[i]&255,removed[i]>>8,0,1,2,3,4};
            od_exchange(frame);
            CHECK(frame[0]==CS_ERR && !memcmp(frame+4,(uint8_t[4]){0},4));
        }
    }
    printf("PASS %u sorted OD entries, widths, access, removed diagnostics and unique storage keys\n",
           (unsigned)ODObjsCount);
}

static void test_motion_exchange(void)
{
    uint8_t target[16] = {0}, result[20];
    const uint32_t sequence = axis_cmd.sequence;
    for (unsigned i=1; i<=50; ++i) {
        const float motion[] = {i, -(float)i, .125f*i};
        memcpy(target, motion, sizeof motion);
        target[12] = i;
        target[14] = 2*i;
        CHECK(sim_frame(0x101, target, 16, result) == 20);
        CHECK(axis_cmd.sequence == sequence && axis_cmd.state == AXIS_IDLE);
    }
    CHECK(axis_cmd.mit.position_rad == 50 && axis_cmd.mit.speed_rad_s == -50);
    CHECK(axis_cmd.mit.torque_nm == 6.25f && axis_cmd.mit.kp == .5f && axis_cmd.mit.kd == 1);
    CHECK(!axis_cfg.mit_reverse && axis_cfg.mit_limit_nm==100);
    CHECK(od_write(0x2206,(uint8_t[]){2},1)==CS_ERR);
    CHECK(od_write(0x2206,(uint8_t[]){1},1)==CS_W_ACK);
    CHECK(!axis_cmd.mit.kp && !axis_cmd.mit.torque_nm);
    const axis_fb_t before = axis_fb;
    axis_fb.position_rad=2; axis_fb.speed_rad_s=-3; axis_fb.output_torque_nm=4;
    CHECK(sim_frame(0x101,target,16,result)==20);
    CHECK(!memcmp(result,(float[]){-2,3,-4},12));
    CHECK(axis_cmd.mit.position_rad==-50 && axis_cmd.mit.speed_rad_s==50);
    CHECK(axis_cmd.mit.torque_nm==-6.25f && axis_cmd.mit.kp==.5f && axis_cmd.mit.kd==1);
    axis_fb=before;
    CHECK(od_write(0x2206,(uint8_t[]){0},1)==CS_W_ACK);
    CHECK(sim_frame(0x101,target,16,result)==20);
    const axis_mit_cmd_t previous = axis_cmd.mit;
    CHECK(sys_update_submit(UPDATE_BEGIN, 128, NULL));
    CHECK(sys_update_state() == UPDATE_RECEIVING);
    memset(target, 0, sizeof target);
    CHECK(sim_frame(0x101, target, 16, result) == 20);
    CHECK(!memcmp(&axis_cmd.mit, &previous, sizeof previous));
    CHECK(sys_request(SYS_ENABLE));
    CHECK((sys_action_receipt()&65535)==(OP_QUEUED<<8|SYS_ENABLE));
    sim_step(2);
    CHECK((sys_action_receipt()&65535)==(OP_REJECTED<<8|SYS_ENABLE));
    CHECK(!enabled && axis_idle(&axis_fb));
    bool ok;
    uint32_t offset;
    sys_update_work(true);
    CHECK(sys_update_result(&ok, &offset) && ok && !offset);
    CHECK(sys_update_submit(UPDATE_ABORT, 1, NULL));
    sys_update_work(true);
    CHECK(sys_update_result(&ok, &offset) && ok && sys_update_state()==UPDATE_IDLE);
    CHECK(sim_frame(0x101, target, 16, result) == 20);
    CHECK(!axis_cmd.mit.kd && !axis_cmd.mit.torque_nm && !enabled);
    puts("PASS PDO replacement, action sequence and update isolation");
}

int main(void)
{
    sim_init();
    test_motion_exchange();
    check_dictionary();
    CHECK(axis_current_cfg.modulation==.9f && axis_encoder_calib_cfg.align_current_a==20);
    for (unsigned i=0x2220;i<=0x2231;++i) {
        uint8_t d[8]={CS_R,i,0x22};
        od_exchange(d);
        CHECK(d[0]==(i==0x2226 ? CS_R_ACK_1 : (i==0x2220 || i==0x2230) ? CS_R_ACK_4 : CS_ERR));
        d[0]=i==0x2226 ? CS_W_1 : (i==0x2224 || i==0x2225) ? CS_W_2 : CS_W_4;
        od_exchange(d);
        CHECK(d[0]==(i==0x2220 || i==0x2226 || i==0x2230 ? CS_W_ACK : CS_ERR));
    }
    for (unsigned i=0;i<256;i++) {
        uint8_t d[8]={CS_W_1,0x26,0x22,0,i};
        od_exchange(d);
        CHECK(d[0]==(i==1 ? CS_W_ACK : CS_ERR));
    }
    CHECK(axis_encoder_calib_cfg.kind==1);
    puts("PASS calibration type u8, limited calibration and identification SDO");
    sys_fb.calibrated=false;
    const uint32_t previous_trips = sys_fault_status.trips;
    sim_step(5);
    CHECK(test_word() & 8u);
    CHECK(led == SYS_LED_ERR && sys_fault_status.trips == previous_trips);
    CHECK(!sys_action_ready(SYS_ENABLE) && !sys_action_ready(SYS_IDENTIFY) && !sys_action_ready(SYS_ZERO));
    CHECK(!sys_action_ready(SYS_CLEAR));
    CHECK(sim_frame(0x101,data,16,reply)==20);
    CHECK(!reply[16] && reply[17]==0x10 && !reply[18] && !reply[19]);
    sys_params_status.failed=1;
    CHECK(sys_error_bits(sys_errors())==AXIS_FAULT_BIT(AXIS_FAULT_UNCALIBRATED));
    CHECK(!sys_action_ready(SYS_ENABLE));
    send_action(SYS_CALIBRATE);
    sim_step(5);
    sys_params_status.failed=0;
    sim_step(16000);
    CHECK(sys_fb.calibrated && !enabled && !sys_error_bits(sys_errors()));
    CHECK(sim_frame(0x101,data,16,reply)==20 && !memcmp(reply+16,(uint8_t[4]){0},4));
    CHECK(led == SYS_LED_OFF && sys_fault_status.trips == previous_trips);
    CHECK(sys_save_request());
    sim_step(5);
    sys_params_status.saved=0;
    puts("PASS only calibration may energize an uncalibrated drive");
    const unsigned before = writes;
    id = .125f;
    for (int sign = -1; sign <= 1; sign += 2) {
        iq = sign * .25f;
        send_action(0);
        send_action(0);
        float torque, measured;
        memcpy(&torque, reply+8, 4);
        CHECK(OD_read(0x2115,reply+36)==CS_R_ACK_4);
        memcpy(&measured, reply+36, 4);
        CHECK(axis_fb.state==AXIS_IDLE && !axis_fb.pwm_enabled && !enabled && writes==before);
        CHECK(fabsf(axis_current_measured_a.d-id)<.001f && fabsf(measured-iq)<.001f);
        CHECK(fabsf(torque-iq*axis_fb.kt_nm_a)<.001f);
        CHECK(axis_current_voltage_v.d==0 && axis_current_voltage_v.q==0);
    }
    id = iq = 0;
    sim_step(5);
    puts("PASS disabled dq and PDO torque tracking without PWM writes");
    uint8_t apply[4]={0};
    CHECK(!sim_frame(0x102,data,16,reply) && !sim_frame(0x101,data,12,reply));
    for (const char *tag="CSQ"; *tag; ++tag) {
        data[18]=*tag; data[19]='3';
        CHECK(!sim_frame(0x101,data,20,reply));
    }
    data[12]=125; data[14]=25;
    send_action(0);
    send_action(SYS_ENABLE);
    sim_step(500);
    CHECK(enabled && axis_cmd.mit.kp==1.25f && axis_cmd.mit.kd==.25f);
    CHECK(OD_read(0x2110,apply)==CS_R_ACK_4 && apply[0]==AXIS_MIT && apply[3]);
    CHECK(od_write(0x2210,apply,4)==CS_ERR);
    send_action(SYS_DISABLE);
    CHECK(!enabled && axis_cmd.mit.kp==1.25f); // send_action also sends a fresh PDO after disable
    const float setpoint[] = {0.001f,0.0125f,0.03125f};
    memcpy(data,setpoint,sizeof setpoint);
    data[12]=200;
    send_action(0);
    send_action(SYS_ENABLE);
    CHECK(enabled && axis_cmd.mit.kp==2 && axis_cmd.mit.kd==.25f);
    CHECK(axis_cmd.mit.position_rad==setpoint[0] && axis_cmd.mit.speed_rad_s==setpoint[1]);
    CHECK(axis_cmd.mit.torque_nm==setpoint[2]);
    const axis_mit_cmd_t previous={0};
    CHECK(sys_request(SYS_DISABLE));
    sim_step(10);
    CHECK(!enabled && !memcmp(&axis_cmd.mit,&previous,sizeof previous));
    CHECK(sys_request(SYS_ENABLE));
    sim_step(10);
    CHECK(enabled && !memcmp(&axis_cmd.mit,&previous,sizeof previous));
    send_action(SYS_DISABLE);
    memset(data,0,sizeof data);
    send_action(0);
    apply[0]=16; apply[1]=0;
    CHECK(od_write(OD_CONTROL,apply,2)==CS_ERR);
    apply[0]=4;
    CHECK(od_write(OD_CONTROL,apply,2)==CS_ERR);
    CHECK(OD_read(0x2211,apply)==CS_ERR && OD_read(0x2118,apply)==CS_R_ACK_4 && !memcmp(apply,(uint8_t[4]){0},4));
    sys_params_status.saved=0;
    send_action(SYS_ZERO);
    sim_step(30);
    CHECK(!enabled && sys_fb.op[OP_ZERO]==OP_SUCCESS);
    CHECK(!sys_encoder_dirty() && sys_params_status.saved==(1u<<PARAM_ENCODER) && sys_update_permitted());
    CHECK(sys_save_group(PARAM_ENCODER));
    sim_step(4);
    CHECK(!sys_encoder_dirty() && sys_fb.op[OP_SAVE]==OP_SUCCESS);
    sys_params_status.saved=0;
    send_action(SYS_CALIBRATE);
    sim_step(16000);
    CHECK(!enabled && OD_read(0x211c,apply)==CS_R_ACK_4);
    CHECK(sys_fb.op[OP_CALIB]==OP_SUCCESS && !sys_encoder_dirty() && sys_params_status.saved==(1u<<PARAM_ENCODER));
    const float before_ident=axis_current_cfg.resistance_ohm;
    send_action(SYS_IDENTIFY);
    sim_step(26000);
    CHECK(!enabled && OD_read(0x2118,apply)==CS_R_ACK_4);
    float r;
    memcpy(&r,apply,4);
    CHECK(fabsf(r-.052f)<.002f);
    const float limit = axis_current_cfg.current_limit_a;
    const axis_offline_ident_result_t identified = axis_fb.result.motor;
    apply[0]=1;
    CHECK(sys_params_status.saved==(1u<<PARAM_CURRENT) && axis_current_cfg.resistance_ohm!=before_ident);
    CHECK(axis_current_cfg.resistance_ohm==r && sys_fb.op[OP_IDENT]==OP_SUCCESS);
    CHECK(od_write(0x2106,apply,1)==CS_ERR);
    sim_step(10);
    CHECK(sys_params_status.saved==(1u<<PARAM_CURRENT) && !sys_fb.dirty_groups);
    CHECK(sys_save_group(PARAM_CURRENT));
    sim_step(4);
    CHECK(!sys_fb.dirty_groups && sys_params_status.saved==(1u<<PARAM_CURRENT));
    CHECK(sys_save_request());
    sim_step(4);
    CHECK(!sys_fb.dirty_groups && sys_fb.op[OP_SAVE]==OP_SUCCESS);
    CHECK(axis_current_cfg.current_limit_a==limit && axis_current_cfg.resistance_ohm==r);
    CHECK(axis_current_cfg.ld_h==identified.ld_h && axis_current_cfg.lq_h==identified.lq_h);
    CHECK(axis_current_cfg.flux_wb==identified.flux_wb);
    CHECK(axis_fb.kt_nm_a==1.0f);
    CHECK(OD_read(0x2300,apply)==CS_R_ACK_4 && !memcmp(apply,&r,4));
    CHECK(od_write(0x2300,apply,4)==CS_W_ACK);
    sim_step(10);
    apply[0]=1;
    CHECK(od_write(0x2107,apply,1)==CS_ERR);
    puts("PASS model apply, torque calibration independent of flux and protected limits");
    send_action(SYS_ENABLE);
    CHECK(enabled);
    const float invalid=NAN;
    memcpy(data,&invalid,4);
    CHECK(sim_frame(0x101,data,16,reply)==20);
    memset(data,0,16);
    CHECK(sim_frame(0x101,data,16,reply)==20);
    sim_step(10);
    CHECK(!enabled);
    CHECK(OD_read(0x2111,apply)==CS_R_ACK_4 && !apply[0] && apply[1]==3);
    send_action(0);
    send_action(SYS_ENABLE);
    bad_encoder=true;
    send_action(0);
    CHECK(!enabled && axis_fb.fault==AXIS_FAULT_ENCODER);
    CHECK(axis_fb.state==AXIS_IDLE && axis_fb.fault_latched && !axis_idle(&axis_fb));
    CHECK(!sys_action_ready(SYS_ENABLE) && !sys_action_ready(SYS_CALIBRATE) && !sys_action_ready(SYS_CLEAR));
    CHECK(!sys_save_request() && sys_update_permitted());
    CHECK((test_word() & 8u) && sys_fb.phase==SYS_FAULT);
    CHECK(sim_frame(0x101,data,16,reply)==20);
    CHECK(OD_read(0x2504,apply)==CS_R_ACK_4 && apply[0]==AXIS_FAULT_BIT(AXIS_FAULT_ENCODER));
    bad_encoder=false;
    send_action(0);
    CHECK(!axis_fb.fault_active && axis_fb.fault_latched && !sys_action_ready(SYS_ENABLE));
    CHECK(OD_read(0x2505,apply)==CS_R_ACK_4 && apply[0]==AXIS_FAULT_BIT(AXIS_FAULT_ENCODER));
    send_action(SYS_CLEAR);
    sim_step(230);
    CHECK(axis_fb.state==AXIS_IDLE && !enabled);
    CHECK(OD_read(0x2504,apply)==CS_R_ACK_4 && !apply[0]);
    CHECK(OD_read(0x2505,apply)==CS_R_ACK_4 && !apply[0]);
    for (unsigned idx=0x2532; idx<=0x2533; ++idx) {
        CHECK(OD_read(idx,apply)==CS_R_ACK_4 && !memcmp(apply,(uint8_t[4]){0},4));
    }
    send_action(0);
    const unsigned count = starts;
    const float settle = axis_encoder_calib_cfg.settle_s;
    const float too_short = .0767f;
    memcpy(apply,&too_short,4);
    axis_encoder_calib_cfg.settle_s=too_short;
    send_action(SYS_CALIBRATE);
    send_action(0);
    CHECK(!enabled && count==starts && axis_fb.task_status==AXIS_TASK_FAILED &&
          axis_fb.task_error==AXIS_CALIB_BAD_CONFIG);
    axis_encoder_calib_cfg.settle_s=.0768f;
    CHECK(axis_encoder_calib_valid(&axis_encoder_calib_cfg));
    axis_encoder_calib_cfg.settle_s=settle;
    CHECK(!sys_action_ready(SYS_IDENTIFY) && !sys_action_ready(SYS_ENABLE));
    sys_fb.calibrated=true; // separate identification fixture
    const float excitation=axis_offline_ident_cfg.excitation_hz;
    axis_offline_ident_cfg.excitation_hz=20;
    CHECK(axis_offline_ident_valid(&axis_offline_ident_cfg));
    axis_offline_ident_cfg.excitation_hz=1250;
    CHECK(axis_offline_ident_valid(&axis_offline_ident_cfg));
    axis_offline_ident_cfg.excitation_hz=1251;
    send_action(SYS_IDENTIFY);
    send_action(0);
    CHECK(!enabled && count==starts && axis_fb.task_status==AXIS_TASK_FAILED &&
          axis_fb.task_error==AXIS_IDENT_BAD_CONFIG);
    axis_offline_ident_cfg.excitation_hz=excitation;
    puts("PASS calibration time and identification frequency validated before PWM");
    for (unsigned task=SYS_CALIBRATE; task<=SYS_IDENTIFY; ++task) {
        CHECK(sys_request(task));
        sim_step(16);
        CHECK(enabled && axis_fb.task_status==AXIS_TASK_RUNNING);
        CHECK(sys_request(SYS_DISABLE));
        sim_step(16);
        CHECK(!enabled && axis_fb.task_status==AXIS_TASK_INTERRUPTED);
        if (task==SYS_CALIBRATE) {
            CHECK(!sys_action_ready(SYS_ENABLE));
            send_action(SYS_CALIBRATE);
            sim_step(16000);
            CHECK(sys_fb.calibrated);
        }
        send_action(SYS_ENABLE);
        CHECK(enabled && axis_fb.state==AXIS_MIT);
        send_action(SYS_DISABLE);
    }
    check_dual_ntc();
    check_winding_trip(false);
    check_winding_trip(true);
    send_action(SYS_ENABLE);
    CHECK(enabled);
    driver_delta=axis_protection_cfg.driver_trip_c-temp;
    send_action(0);
    CHECK(!enabled && axis_fb.fault==AXIS_FAULT_DRIVER_TEMP);
    CHECK(reply[18] & 4u);
    CHECK(axis_fb.motor_c==temp && axis_fb.driver_c==axis_protection_cfg.driver_trip_c);
    driver_delta=71-temp;
    sim_step(150);
    CHECK(axis_fb.fault_latched && !enabled && !sys_action_ready(SYS_CLEAR));
    driver_delta=0;
    sim_step(230);
    CHECK(axis_idle(&axis_fb) && !enabled && sys_fb.phase==SYS_READY);
    send_action(SYS_ENABLE);
    CHECK(enabled);
    float low=24, high=60;
    CHECK(od_write(0x2279,(uint8_t *)&low,4)==CS_ERR);
    CHECK(od_write(0x227a,(uint8_t *)&high,4)==CS_ERR);
    CHECK(axis_protection_cfg.vbus_low_v==20 && axis_protection_cfg.vbus_high_v==70);
    bus=0;
    send_action(0);
    CHECK(!enabled && axis_fb.fault==AXIS_FAULT_UNDERVOLTAGE);
    bus=30;
    sim_step(150);
    CHECK(axis_fb.fault_latched && !sys_action_ready(SYS_ENABLE));
    send_action(SYS_CLEAR);
    CHECK(axis_fb.state==AXIS_INIT && !enabled);
    sim_step(230);
    CHECK(axis_idle(&axis_fb) && !enabled);
    puts("PASS driver-only hysteresis, disabled recovery and latched bus fault cleared internally");

    sys_params_status.failed = 1;
    sim_step(5);
    CHECK(!(test_word() & (1u<<4)) && sys_fb.phase==SYS_READY && led==SYS_LED_OFF);
    sys_params_status.failed = 0;

    const unsigned trips_before = sys_fault_status.trips;
    const uint32_t link = AXIS_FAULT_BIT(AXIS_FAULT_CAN_TIMEOUT);
    const uint32_t uncal = AXIS_FAULT_BIT(AXIS_FAULT_UNCALIBRATED);
    sys_fb.calibrated=false;
    sys_can_tick(1001);
    sim_step(5);
    CHECK(sys_error_bits(sys_errors())==(uncal|link) && !sys_action_ready(SYS_CALIBRATE));
    CHECK(sys_fault_status.trips==trips_before+1 && sys_fault_status.last_errors==(uncal|link));
    sys_can_rx_isr(1002);
    sim_step(5);
    CHECK(sys_error_bits(sys_errors())==uncal && sys_fault_status.severity==SYS_UNCALIBRATED);
    CHECK(!sys_action_ready(SYS_ENABLE) && sys_request(SYS_CALIBRATE));
    sim_step(10);
    CHECK(enabled);
    sys_can_tick(2003);
    sim_step(10);
    CHECK(!enabled && sys_fb.op[OP_CALIB]==OP_INTERRUPTED && sys_fault_status.trips==trips_before+2);
    sys_can_rx_isr(2004);
    sys_fb.calibrated=true;
    sim_step(5);
    CHECK(sys_request(SYS_ENABLE));
    sys_can_tick(3005);
    sys_can_rx_isr(3006); // recovered before the supervisor consumed the queued start
    sim_step(20);
    CHECK(!enabled && !sys_error_bits(sys_errors()) && axis_idle(&axis_fb));
    CHECK(sys_fault_status.trips==trips_before+3 && sys_fault_status.last_errors==link);
    CHECK(led==SYS_LED_OFF && sys_fault_status.severity==SYS_OK);
    sys_can_rx_isr(UINT32_MAX-500u);
    sim_step(5);
    sys_can_tick(499);
    CHECK(!sys_error_bits(sys_errors()));
    sys_can_tick(500);
    CHECK(sys_error_bits(sys_errors())==link);
    sys_can_rx_isr(501);
    sim_step(5);
    puts("PASS System storage isolation, combined faults, calibration cancellation, CAN gap and tick wrap");

    for (unsigned id=1;id<=127;++id) {
        const unsigned pulses = sys_led_pulses(id);
        CHECK(pulses == (id <= 9 ? id : 1));
        for (unsigned i=0;i<pulses*2+4;++i) {
            bool on;
            unsigned ms = sys_led_step(SYS_LED_ON,pulses,i,&on);
            CHECK(on==!(i%2) && ms==(i==pulses*2+3?1200:i==pulses*2-1?450:i<pulses*2?180:65));
            CHECK(sys_led_step(SYS_LED_ERR,pulses,i,&on)==50);
            if (i<pulses*2) CHECK(sys_led_step(SYS_LED_OFF,pulses,i,&on)==(i==pulses*2-1?1200:180));
        }
    }
    puts("PASS LED nodes 1..9, fallback 10..127, enable suffix and fault priority");
    puts("PASS MC PDO5 and SDO, zero, calibration, identification, stop and recovery");
    return 0;
}
#endif
