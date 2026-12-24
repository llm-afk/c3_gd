/* 真实 FlashDB + FAL。仅替换片内 Flash 和任务等待，在两个进程间模拟掉电重启。 */
#include <stdlib.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
#include "axis.h"
#include "sys_params.h"
#include "com_can.h"
#include <math.h>
#include "host_pdo.h"
#include "od.h"
#include "sys_control.h"
extern axis_cmd_t axis_cmd; // 测试专用，正式接口不暴露可写命令。

#include "sys_led.h"
void sys_led_request_state(sys_led_state_t state) { (void)state; }
#include "sys_update.h"
#include "fal.h"

// fal_def.h 在非调试配置下会将 assert 定义为空。主机校验必须始终求值。
#define CHECK(expr) do { if (!(expr)) { fprintf(stderr, "line %d: %s\n", \
    __LINE__, #expr); exit(1); } } while (0)

static inline uint16_t test_word(void)
{
    uint8_t data[4];
    CHECK(OD_read(OD_STATUS, data)==CS_R_ACK_2);
    return data[0] | ((uint16_t)data[1]<<8);
}

static unsigned char memory[PARAMS_SIZE];
static unsigned writes, erases, starts;
static FILE *capture;

static void checkpoint(void)
{
    if (capture) CHECK(fwrite(memory,1,PARAMS_SIZE,capture)==PARAMS_SIZE);
}
static bool enabled, inject_request;
#ifdef GD_SWEEP
static float injected_a,temp=30;
static bool changed_pwm;
static void read_enc(axis_encoder_fb_t *f) { *f=(axis_encoder_fb_t){0}; }
static void read_current(axis_phase_current_t *i) { *i=(axis_phase_current_t){.ia=injected_a}; }
static float sweep_temp(void) { return temp; }
static void duty(const axis_pwm_duty_t *x) { if (enabled && fabsf(x->duty_a-.5f)>.0001f) changed_pwm=true; }
#endif
static jmp_buf resume;
#ifndef GD_SWEEP
static void read_enc(axis_encoder_fb_t *f) { *f = (axis_encoder_fb_t){.pri_raw=101,.sec_raw=201,.pri_valid=true,.sec_valid=true}; }
static void read_current(axis_phase_current_t *i) { *i = (axis_phase_current_t){0}; }
#endif
static bool pwm(void) { return enabled; }
static void output(bool on)
{
    if (on) {
        CHECK(!sys_params_write_allowed());
        ++starts;
    }
    enabled = on;
}
static float sensor(void) { return 30; }
#ifndef GD_SWEEP
static void duty(const axis_pwm_duty_t *x) { (void)x; }
#endif
static axis_fault_t platform_trip;
static axis_fault_t trip(void) { return platform_trip; }
#ifdef GD_SWEEP
const axis_ops_t axis_ops = {read_enc, read_current, sensor, sweep_temp, sensor, pwm, output, duty, trip};
#else
const axis_ops_t axis_ops = {read_enc, read_current, sensor, sensor, sensor, pwm, output, duty, trip};
#endif

static unsigned local(long addr, size_t n)
{
    CHECK((addr >= PARAMS_OFFSET && (size_t)addr + n <= PARAMS_OFFSET + PARAMS_SIZE));
    return (unsigned)(addr - PARAMS_OFFSET);
}

static int read_flash(long addr, uint8_t *data, size_t n)
{
    memcpy(data, memory + local(addr, n), n);
    return (int)n;
}

static int write_flash(long addr, const uint8_t *data, size_t n)
{
    CHECK(!enabled && sys_params_write_allowed());
    if (inject_request) {
        inject_request = false;
        CHECK(!sys_params_request_save(PARAM_ENCODER));
    }
    CHECK(!(addr % 8) && !(n % 8));
    unsigned off = local(addr, n);
    for (size_t i=0; i<n; ++i) {
        CHECK((memory[off+i] & data[i]) == data[i]);
        memory[off+i] = data[i];
#ifdef C3_GD
        if (i%4 == 3) checkpoint(); // every physical 32-bit FMC write
#else
        if (i%8 == 7) checkpoint();
#endif
    }
    ++writes;
    return (int)n;
}

static int erase_flash(long addr, size_t n)
{
    CHECK(!enabled && sys_params_write_allowed());
    CHECK(!(addr % FLASH_PAGE_SIZE) && !(n % FLASH_PAGE_SIZE));
    for (size_t i=0; i<n; i+=FLASH_PAGE_SIZE) {
        memset(memory + local(addr,n) + i, 0xff, FLASH_PAGE_SIZE);
        checkpoint();
    }
    ++erases;
    return (int)n;
}

const struct fal_flash_dev internal_flash = {
    .name = FAL_DEVICE_NAME, .addr = 0x08000000, .len = FLASH_SIZE,
    .blk_size = FLASH_PAGE_SIZE, .ops = {NULL,read_flash,write_flash,erase_flash}, .write_gran = 64
};

void test_task_yield(void) { longjmp(resume, 1); }
static void background(void)
{
    if (!setjmp(resume)) sys_params_task(NULL);
}

static void ticks(unsigned n, bool worker)
{
    for (unsigned k=0; k<n; ++k) {
        sys_loop();
        for (unsigned i=0; i < AXIS_FAST_HZ / AXIS_SLOW_HZ; ++i) axis_fast_loop();
        if (worker) background();
    }
}

static void service(void)
{
    ticks(12, true);
    CHECK(!sys_params_write_allowed());
}

static void check_feedback_fence(void)
{
    const unsigned before = writes;
    CHECK(sys_params_request_save(PARAM_NODE_ID));
    CHECK(!sys_params_poll(false));
    CHECK(!sys_params_status.request && sys_params_status.failed==1);
    CHECK(!sys_params_request_save(PARAM_NODE_ID));
    service();
    CHECK(writes==before && !sys_params_status.request);
    CHECK(sys_params_request_save(PARAM_NODE_ID));
    enabled = true;
    CHECK(!sys_params_poll(true));
    background();
    CHECK(!sys_params_write_allowed() && writes==before && !sys_params_status.request);
    enabled = false;
    service();
    CHECK(sys_params_status.failed==1 && writes==before);
    CHECK(sys_params_request_save(PARAM_NODE_ID));
    service();
    CHECK(!sys_params_status.failed && sys_params_status.saved==1 && writes==before);
    puts("PASS stale feedback and live PWM fail without retry");
}

static uint8_t command(uint16_t action)
{
    uint8_t data[4] = {action};
    return od_write(OD_CONTROL,data,2);
}

static void calibrated_fixture(void)
{
    axis_encoder_cfg.table.length=AXIS_ENCODER_POINTS;
    sys_fb.calibrated=true;
}

// A request cannot borrow a prior idle sample. A grant lapses if the worker is delayed
// through a gap, even when valid samples resume before its first write.
static void save_fence(unsigned mode)
{
    memset(memory,0xff,sizeof memory);
    sys_fb.calibrated = sys_params_load();
    ticks(230,true);
    calibrated_fixture();
    uint8_t value[4]={7};
    CHECK(sys_write_param(&node_id,value,1));
    const unsigned before = writes, erased = erases;
    sys_loop();
    CHECK(sys_save_group(PARAM_NODE_ID));
    if (mode != 0) {
        if (mode == 1) platform_trip = AXIS_FAULT_BREAK;
        axis_fast_loop();
        if (mode == 2) {
            platform_trip = AXIS_FAULT_BREAK;
            axis_fast_loop();
            platform_trip = AXIS_FAULT_NONE; // First healthy snapshot cannot mask the latch.
        }
    }
    sys_loop();
    CHECK(sys_params_write_allowed() == (mode >= 3));
    if (mode == 3) platform_trip = AXIS_FAULT_BREAK;
    if (mode == 4) {
        sys_loop(); // Grant outstanding, but no new samples.
        ticks(5,false);
    }
    CHECK(sys_params_write_allowed() == (mode == 5));
    background();
    service();
    CHECK(!enabled && !starts && !sys_params_status.request && erases == erased);
    CHECK((writes != before) == (mode == 5));
    CHECK(sys_fb.op[OP_SAVE] == (mode == 5 ? OP_SUCCESS : OP_FAILED));
    CHECK(sys_fb.dirty_groups == (mode == 5 ? 0u : (1u << PARAM_NODE_ID)));
}

static void retry_test(void)
{
    ticks(230,true);
    const unsigned before = writes;
    uint8_t value[4] = {1};
    CHECK(od_write(0x2108, value, 1) == CS_ERR);

    calibrated_fixture();
    CHECK(sys_request(SYS_ZERO));
    ticks(10, false);
    CHECK(sys_params_status.request && writes==before && sys_encoder_dirty());
    CHECK(sys_fb.op[OP_SAVE]==OP_RUNNING && !sys_update_permitted());
    ticks(3,false);
    CHECK(sys_params_status.request == (1u << PARAM_ENCODER));
    CHECK(sys_fb.op[OP_SAVE] == OP_RUNNING && !enabled);
    CHECK(!sys_write_param(&node_id, value, 1));
    // 存储任务调度前模拟硬件失能反馈变化，后台复核必须拒绝。
    enabled = true;
    background();
    enabled = false;
    service();
    CHECK(sys_fb.op[OP_ZERO] == OP_SUCCESS);
    CHECK(sys_fb.op[OP_SAVE] == OP_FAILED && (test_word() & 1024u));
    CHECK(!sys_params_status.request && writes == before);
    CHECK(axis_encoder_cfg.pri_zero == (uint16_t)-101 && axis_encoder_cfg.sec_zero == 201);

    float modulation = .87f;
    memcpy(value, &modulation, sizeof modulation);
    CHECK(od_write(0x2201, value, 4) == CS_W_ACK);
    CHECK(sys_params_status.request == (1u<<PARAM_CURRENT));
    service();
    CHECK(sys_fb.op[OP_SAVE] == OP_SUCCESS && (test_word() & 1024u));
    CHECK(sys_params_status.failed == (1u << PARAM_ENCODER));

    value[0] = 1;
    CHECK(od_write(OD_SAVE, value, 1) == CS_W_ACK);
    service();
    CHECK(sys_fb.op[OP_SAVE] == OP_SUCCESS && !(test_word() & 1024u));
    CHECK(!sys_params_status.failed && sys_params_status.saved == (1u << PARAM_COUNT)-1u);
    CHECK(od_write(0x2108, value, 1) == CS_ERR);


    modulation = .86f;
    memcpy(value, &modulation, sizeof modulation);
    CHECK(od_write(0x2201, value, 4) == CS_W_ACK);
    CHECK(sys_params_status.request == (1u<<PARAM_CURRENT));
    ticks(3, false);
    enabled = true;
    background();
    enabled = false;
    service();
    CHECK(sys_fb.op[OP_SAVE] == OP_FAILED && axis_current_cfg.modulation == modulation);
    CHECK(!enabled);
    CHECK(sys_fb.dirty_groups==(1u<<PARAM_CURRENT));
    CHECK(sys_save_group(PARAM_CURRENT));
    service();
    CHECK(!sys_fb.dirty_groups && sys_fb.op[OP_SAVE]==OP_SUCCESS);
    puts("PASS RAM-only changes, explicit save failure retains RAM, isolated group retry");
}

static void zero_test(void)
{
    ticks(230,true);
    unsigned before=writes;
    const uint16_t electrical=axis_encoder_cfg.electrical_zero;
    uint8_t value[4] = {2};
    CHECK(od_write(OD_SAVE,value,1)==CS_ERR && writes==before);
    calibrated_fixture();
    CHECK(sys_request(SYS_ZERO));
    service();
    CHECK(axis_fb.task==AXIS_TASK_ZERO && axis_fb.task_status==AXIS_TASK_SUCCESS);
    CHECK(axis_encoder_cfg.electrical_zero==electrical && axis_fb.position_rad==0 && writes>before && axis_fb.state==AXIS_IDLE);
    CHECK(sys_params_status.saved==(1u<<PARAM_ENCODER) && !sys_params_status.request && !sys_encoder_dirty());
    CHECK(sys_fb.op[OP_SAVE] == OP_SUCCESS && !(test_word() & 1024u));
    before = writes;
    command(SYS_ENABLE);
    service();
    CHECK(enabled);
    value[0]=1;
    CHECK(od_write(OD_SAVE,value,1)==CS_ERR && !sys_params_status.request);
    CHECK(OD_read(OD_SAVE,value)==CS_R_ACK_1 && value[0]==OP_REJECTED);
    command(SYS_DISABLE);
    service();
    CHECK(!enabled && writes==before && !sys_params_status.request);
    value[0]=1;
    CHECK(od_write(OD_SAVE,value,1)==CS_W_ACK);
    ticks(10,false);
    CHECK(sys_fb.op[OP_SAVE]==1 && writes==before);
    CHECK(command(SYS_ENABLE)==CS_W_ACK);
    ticks(3,false);
    CHECK(!enabled);
    service();
    CHECK(sys_fb.op[OP_SAVE]==2 && writes>before && !enabled);
    CHECK(sys_params_status.saved==((1u<<PARAM_COUNT)-1) && !sys_params_status.failed);
    before=writes;
    value[0]=1;
    CHECK(od_write(OD_SAVE,value,1)==CS_W_ACK);
    service();
    CHECK(sys_fb.op[OP_SAVE]==2 && writes==before);
    puts("PASS IDLE zero auto-save, rejected while running, explicit save, busy guard and unchanged value");
}

static void save_image(const char *path)
{
    FILE *f=fopen(path,"wb");
    CHECK(f && fwrite(memory,1,PARAMS_SIZE,f)==PARAMS_SIZE);
    CHECK(fclose(f)==0);
}

extern bool mock_boot, mock_write_fail, mock_corrupt;
extern unsigned mock_erased;

static void transfer(unsigned cmd, uint32_t value, const uint8_t *data, bool ok, uint32_t end)
{
    bool result;
    uint32_t count;
    CHECK(sys_update_submit(cmd, value, data));
    CHECK(!sys_update_result(&result, &count));
    CHECK(!sys_update_submit(cmd, value, data));
    ticks(1, true);
    CHECK(sys_update_result(&result, &count) && result == ok && count == end);
    CHECK(!sys_update_result(&result, &count));
}

static void update_test(unsigned size)
{
    static uint8_t image[C3_IMAGE_MAX + UPDATE_BLOCK_SIZE];
    const uint32_t vectors[] = {C3_RAM_END, C3_APP_BASE + 9};
    memcpy(image,vectors,8);
    for (unsigned i=8; i<size-4; ++i) image[i]=(uint8_t)(i*17);
    memcpy(image+size-12,"C3APP001",8);
    const uint32_t crc=c3_crc32(image,size-4);
    memcpy(image+size-4,&crc,4);
    memset(memory,0xff,sizeof memory);
    sys_fb.calibrated = sys_params_load();
    calibrated_fixture();
    CHECK(!sys_update_submit(UPDATE_BEGIN, size, NULL));
    ticks(230,true);
    const unsigned before=writes;
    const uint32_t original=c3_crc32(memory,sizeof memory);
    mock_boot=false;
    CHECK(!sys_update_submit(UPDATE_BEGIN, size, NULL));
    mock_boot=true;
    CHECK(!sys_update_submit(UPDATE_BEGIN, C3_IMAGE_MAX+1, NULL));
    CHECK(!sys_update_submit(UPDATE_BEGIN, 48, NULL));
    command(SYS_ENABLE);
    ticks(5,true);
    CHECK(enabled && !sys_update_submit(UPDATE_BEGIN, size, NULL));
    ticks(550,true);
    CHECK(enabled && sys_update_submit(UPDATE_BEGIN, size, NULL));
    CHECK(!sys_params_write_allowed());
    ticks(10,true);
    bool began;
    uint32_t offset;
    CHECK(!enabled && sys_update_result(&began,&offset) && began && !offset);
    transfer(UPDATE_ABORT,1,NULL,true,0);
    command(SYS_DISABLE);
    service();
    transfer(UPDATE_BEGIN,size,NULL,true,0);
    CHECK(sys_params_busy() && !sys_save_request() && !sys_action_ready(SYS_ENABLE));
    CHECK(!sys_params_request_all() && !sys_update_submit(UPDATE_COMMIT,crc,NULL));
    CHECK(!sys_update_submit(UPDATE_BLOCK,1,image));
    command(SYS_ENABLE);
    service();
    CHECK(!enabled && (test_word() & 0x8080u) == 0x8080u);
    transfer(UPDATE_ABORT,1,NULL,true,0);
    service();
    CHECK(!enabled && !sys_params_busy());
    transfer(UPDATE_BEGIN,size,NULL,true,0);
    ticks(4999,true);
    CHECK(sys_update_state()==UPDATE_RECEIVING);
    ticks(1,true);
    CHECK(sys_update_state()==UPDATE_IDLE && !enabled);
    transfer(UPDATE_BEGIN,size,NULL,true,0);
    mock_write_fail=true;
    transfer(UPDATE_BLOCK,0,image,false,0);
    mock_write_fail=false;
    service();
    transfer(UPDATE_BEGIN,size,NULL,true,0);
    mock_corrupt=true;
    transfer(UPDATE_BLOCK,0,image,false,0);
    mock_corrupt=false;
    service();
    CHECK(!c3_request_valid(update_port.request));
    for (unsigned good=0; good<2; ++good) {
        mock_erased=0;
        transfer(UPDATE_BEGIN,size,NULL,true,0);
        for (unsigned off=0; off<size; off+=UPDATE_BLOCK_SIZE) {
            const unsigned end=off+UPDATE_BLOCK_SIZE;
            transfer(UPDATE_BLOCK,off,image+off,true,end>size?size:end);
            CHECK(!sys_update_submit(UPDATE_BLOCK,off,image+off));
        }
        CHECK(mock_erased==(size+C3_PAGE_SIZE-1)/C3_PAGE_SIZE);
        CHECK(!memcmp(update_port.stage,image,size));
        for (unsigned i=size; i%8; ++i) CHECK(update_port.stage[i]==0xff);
        transfer(UPDATE_COMMIT,good ? crc : crc^1,NULL,good,size);
        service();
        CHECK(c3_request_valid(update_port.request)==(bool)good);
        if (!good) for (unsigned i=0;i<250;++i) CHECK(!sys_update_restart_due());
    }
    CHECK(sys_update_state()==UPDATE_RESTART && !sys_save_request() && !sys_action_ready(SYS_ENABLE));
    CHECK(c3_image_valid(update_port.stage,update_port.request) && !enabled);
    for (unsigned i=0;i<199;++i) CHECK(!sys_update_restart_due());
    CHECK(sys_update_restart_due());
    CHECK(writes==before && c3_crc32(memory,sizeof memory)==original);
    printf("PASS update %u bytes, interlocks, timeout, corrupt write, CRC, no parameter changes\n",size);
}

static void configure_encoder(unsigned version)
{
    axis_encoder_cfg.pri_zero=version;
    axis_encoder_cfg.sec_zero=(uint16_t)(version*3);
    axis_encoder_cfg.electrical_zero=(uint16_t)(version*5);
    axis_encoder_cfg.table.length=64;
    axis_encoder_cfg.table.origin=(uint16_t)(version*7);
    for (int i=0; i<64; ++i) axis_encoder_cfg.table.error_q6[i]=(i-32)*(int)version;
}

#ifdef C3_GD
#include "kth_window.h"
volatile kth_window_t gd_kth_window;
volatile uint32_t gd_diag[19], gd_stage, gd_gate_failure;
#define TEST_BREAK_A 105
#define TEST_LIMIT_A 100
#else
#define TEST_BREAK_A 125
#define TEST_LIMIT_A 100
#endif

static void capture_saves(const char *path)
{
    memset(memory,0xff,sizeof memory);
    sys_fb.calibrated = sys_params_load();
    configure_encoder(21);
    node_id=17;
    axis_cfg.hw_overcurrent_a=TEST_BREAK_A;
    axis_current_cfg.current_limit_a=TEST_LIMIT_A;
    ticks(230,true);
    CHECK(sys_params_request_all());
    service();
    CHECK(!sys_params_status.failed);
    capture=fopen(path,"wb");
    CHECK(capture);
    checkpoint();
    configure_encoder(22);
    CHECK(sys_params_request_save(PARAM_ENCODER));
    service();
    CHECK(!sys_params_status.failed);
    FILE *file=capture;
    capture=NULL;

    // 每次回收开始前记录旧版本，完整覆盖含擦除和有效键迁移的那一次写入。
    unsigned initial=erases;
    const long pos=ftell(file);
    for (unsigned i=0; i<600 && erases==initial; ++i) {
        CHECK(!fseek(file,pos,SEEK_SET));
        capture=file;
        checkpoint();
        configure_encoder(21 + i%3);
        CHECK(sys_params_request_save(PARAM_ENCODER));
        service();
        CHECK(!sys_params_status.failed);
        capture=NULL;
    }
    CHECK(erases>initial);
    CHECK(!fclose(file));
#ifdef C3_GD
    for (unsigned i=0;i<1000;++i) {
        configure_encoder(21+i%3);
        CHECK(sys_params_request_save(PARAM_ENCODER));
        service();
        CHECK(!sys_params_status.failed);
    }
    printf("PASS 1000 additional GD encoder saves, %u total erases\n",erases);
#endif
}

static void reboot_snapshot(const char *path)
{
    FILE *f=fopen(path,"rb");
    CHECK(f && fread(memory,1,PARAMS_SIZE,f)==PARAMS_SIZE);
    fclose(f);
#ifdef C3_GD
    // Poison RAM before restore so factory defaults cannot hide a missed load.
    axis_cfg.hw_overcurrent_a=0;
    axis_current_cfg.current_limit_a=0;
#endif
    sys_fb.calibrated = sys_params_load();
    CHECK(sys_params_status.loaded==(1u<<PARAM_COUNT)-1 && !sys_params_status.failed);
    CHECK(node_id==17 && axis_cfg.hw_overcurrent_a==TEST_BREAK_A);
    CHECK(axis_current_cfg.current_limit_a==TEST_LIMIT_A && axis_config_valid());
    const axis_encoder_cfg_t saved=axis_encoder_cfg;
    CHECK(saved.pri_zero>=21 && saved.pri_zero<=23);
    // 每个键只能是完整旧值或完整新值，不承诺不同键属于同一次提交。
    CHECK(saved.sec_zero%3==0 && saved.sec_zero/3>=21 && saved.sec_zero/3<=23);
    CHECK(saved.electrical_zero%5==0 && saved.electrical_zero/5>=21 && saved.electrical_zero/5<=23);
    CHECK(saved.table.origin/7>=21 && saved.table.origin/7<=23);
    configure_encoder(saved.table.origin/7);
    CHECK(!memcmp(&saved.table,&axis_encoder_cfg.table,sizeof saved.table));
    ticks(230,true);
    CHECK(axis_fb.state==AXIS_IDLE && !enabled && !starts);
    configure_encoder(24);
    CHECK(sys_params_request_save(PARAM_ENCODER));
    service();
    CHECK(!sys_params_status.failed);
}

// 公开参数的独立预期表。下限按本夹具 20 A 校准和 8 A 辨识约束测试。
typedef struct {
    uint16_t index;
    float low, high, sample;
} parameter_case_t;

static const parameter_case_t parameter_cases[] = {
    {0x2200,20,100,85}, {0x2201,.001f,1,.76f}, {0x2202,1,2000,302},
    {0x2203,1,2000,391}, {0x2204,0,.0001f,.00003f}, {0x2205,.1f,100,52},
    {0x2220,.01f,85,17},
    {0x2230,.01f,85,7},
    {0x2251,.1f,500,25}, {0x2252,1,1500,100},
    {0x225a,-20,20,3}, {0x225b,-20,20,-4},
    {0x2260,.01f,100,3}, {0x2261,.01f,100,3}, {0x2262,0,10,.04f},
    {0x2263,-50,200,25}, {0x2264,0,10,.01f},
    {0x2270,60,150,88}, {0x2271,60,100,86}, {0x2272,60,150,130}, {0x2273,1,99,75},
    {0x2279,20,29,24}, {0x227a,31,70,60},
    {0x2300,1e-9f,9.999f,.06f}, {0x2301,1e-9f,.09999f,.00004f},
    {0x2302,1e-9f,.09999f,.00005f}, {0x2303,1e-9f,.9999f,.005f},
};

static void check_field(unsigned index, float expected)
{
    uint8_t data[4];
    CHECK(OD_read(index,data)==CS_R_ACK_4);
    if (memcmp(data,&expected,4)) fprintf(stderr,"readback mismatch 0x%04x\n",index);
    CHECK(!memcmp(data,&expected,4));
}

static void write_field(unsigned index, float value, bool allow)
{
    uint8_t data[4];
    memcpy(data,&value,4);
    const bool accepted = od_write(index,data,4)==CS_W_ACK;
    if (accepted!=allow) fprintf(stderr,"index 0x%04x, value %.10g, accepted=%d\n",index,value,accepted);
    CHECK(accepted==allow);
    if (allow) {
        CHECK(sys_params_status.request);
        const sys_field_t *field = NULL;
        for (size_t k=0; k<ODObjsCount; ++k)
            if (ODList[k].index==index) field=sys_field_find(ODList[k].obj,4);
        CHECK(field && sys_params_status.request==(1u<<field->group));
        service();
        CHECK(!sys_params_status.failed && sys_params_status.saved==(1u<<field->group));
        check_field(index,value);
    }
}

static void parameter_test(const char *path, bool reboot)
{
    memset(memory,0xff,sizeof memory);
    if (reboot) {
        FILE *file=fopen(path,"rb");
        CHECK(file && fread(memory,1,PARAMS_SIZE,file)==PARAMS_SIZE);
        fclose(file);
    }
    sys_fb.calibrated = sys_params_load();
    ticks(230,true);
    CHECK(axis_fb.state==AXIS_IDLE && !enabled && axis_config_valid());
    const unsigned count=sizeof parameter_cases/sizeof parameter_cases[0];
    uint8_t kind[4]={0};
    CHECK(OD_read(0x2226,kind)==CS_R_ACK_1 && kind[0]==1);
    // Internal settings persist through FlashDB without an SDO address.
    const struct { float *field; float low, high, sample; } internal[] = {
        {&axis_cfg.hw_overcurrent_a,105,130,120},
        {&axis_encoder_calib_cfg.ramp_s,.01f,60,1},
        {&axis_encoder_calib_cfg.settle_s,.0768f,60,.5f},
        {&axis_encoder_calib_cfg.scan_rad_s,.1f,200,27},
        {&axis_offline_ident_cfg.excitation_hz,20,1250,500},
    };
    if (!reboot) {
        const uint16_t pair=7, skip=15;
        CHECK(sys_write_param(&axis_encoder_calib_cfg.pair_turns,(const uint8_t *)&pair,2));
        CHECK(sys_write_param(&axis_encoder_calib_cfg.skip_order,(const uint8_t *)&skip,2));
        CHECK(!sys_params_status.request && sys_save_group(PARAM_ENCODER_CALIB));
        service();
    }
    CHECK(axis_encoder_calib_cfg.pair_turns==7 && axis_encoder_calib_cfg.skip_order==15);
    for (unsigned i=0; i<sizeof internal/sizeof *internal; ++i) {
        float *ram=internal[i].field;
        if (!reboot) {
            const float values[]={NAN,INFINITY,-INFINITY,internal[i].low,internal[i].high,internal[i].sample};
            for (unsigned j=0;j<sizeof values/sizeof *values;++j)
                CHECK(sys_write_param(ram,(const uint8_t *)&values[j],4)==(j>=3));
            const sys_field_t *field=sys_field_find(ram,4);
            CHECK(field && sys_params_request_field(field));
            service();
            CHECK(!sys_params_status.failed);
        }
        CHECK(*ram==internal[i].sample);
    }
    static const uint16_t encoder_values[] = {1,1,1234,4567,7890};
    for (unsigned i=0; i<5; ++i) {
        const unsigned width = i<2 ? 1 : 2;
        uint8_t value[4]={0};
        if (!reboot) {
            value[0]=2;
            if (width==1) CHECK(od_write(0x2255+i,value,1)==CS_ERR);
            memcpy(value, &encoder_values[i], width);
            CHECK(od_write(0x2255+i,value,width)==CS_W_ACK);
            CHECK(sys_params_status.request==(1u<<PARAM_ENCODER));
            service();
            CHECK(sys_fb.op[OP_SAVE]==OP_SUCCESS);
        }
        CHECK(OD_read(0x2255+i,value)==(width==1 ? CS_R_ACK_1 : CS_R_ACK_2));
        CHECK(!memcmp(value,&encoder_values[i],width));
    }
    if (!reboot) {
        write_field(0x2205,0,false);
        write_field(0x2205,-1,true);
        CHECK(sys_fields_pending() && axis_cfg.mit_limit_nm>0 && !sys_action_ready(SYS_ENABLE));
        write_field(0x2205,axis_cfg.mit_limit_nm,true);
        CHECK(!sys_fields_pending());
        CHECK(od_write(0x2206,(uint8_t[]){1},1)==CS_W_ACK);
        CHECK(sys_params_status.request==(1u<<PARAM_AXIS));
        service();
    }
    CHECK(axis_cfg.mit_reverse==1);
    if (reboot) {
        const uint32_t expected=(1u<<PARAM_NODE_ID)|(1u<<PARAM_AXIS)|
            (1u<<PARAM_CURRENT)|(1u<<PARAM_ENCODER_CALIB)|(1u<<PARAM_OFFLINE_IDENT)|(1u<<PARAM_ENCODER)|(1u<<PARAM_RESISTANCE)|(1u<<PARAM_PROTECTION);
        CHECK(node_id==127 && sys_params_status.loaded==expected && !sys_params_status.failed);
        for (unsigned i=0; i<count; ++i) check_field(parameter_cases[i].index,parameter_cases[i].sample);
        CHECK(!writes && !erases && !starts);
        puts("PASS 38 SDO and 7 internal values recovered after power cycle without rewriting");
        return;
    }
    uint8_t data[4]={0};
    CHECK(od_write(0x2040,data,1)==CS_ERR && node_id==1);
    data[0]=128;
    CHECK(od_write(0x2040,data,1)==CS_ERR && node_id==1);
    data[0]=127;
    CHECK(od_write(0x2040,data,1)==CS_W_ACK);
    CHECK(sys_params_status.request==(1u<<PARAM_NODE_ID));
    service();
    CHECK(node_id==127 && !sys_params_status.failed);
    for (unsigned i=0; i<3; ++i) {
        unsigned index = i ? 0x2252+i : 0x2250;
        CHECK(OD_read(index,data)==CS_R_ACK_2);
        CHECK(od_write(index,data,2)==CS_W_ACK);
        CHECK(sys_params_status.request==(1u<<PARAM_ENCODER));
        service();
    }
    for (unsigned i=0; i<count; ++i) {
        const parameter_case_t p=parameter_cases[i];
        CHECK(od_write(p.index,data,1)==CS_ERR && od_write(p.index,data,2)==CS_ERR);
        const unsigned before=writes;
        write_field(p.index,NAN,false);
        write_field(p.index,INFINITY,false);
        write_field(p.index,-INFINITY,false);
        CHECK(writes==before && !sys_params_status.request);
        write_field(p.index,p.low,true);
        write_field(p.index,p.high,true);
        write_field(p.index,p.sample,true);
        const unsigned changed=writes;
        write_field(p.index,p.sample,true);
        CHECK(changed==writes);
    }
    for (unsigned i=0; i<4; ++i) {
        write_field(0x2240+i,1,false);
        write_field(0x2310+i,1,false);
    }
    CHECK(!starts);
    for(unsigned i=0;i<4;++i) {
        write_field(0x2270+i,0,false);
        float old;
        uint8_t bytes[4];
        CHECK(OD_read(0x2270+i,bytes)==CS_R_ACK_4);
        memcpy(&old,bytes,4);
        write_field(0x2270+i,(float[]){151,101,151,100}[i],true);
        write_field(0x2270+i,old,true);
    }
    save_image(path);
    write_field(0x2279,19,true);
    write_field(0x227a,71,true);
    // 30 V 失能平台允许预设其他工作范围，校验不依赖实时采样。
    write_field(0x2279,36,true);
    write_field(0x2279,24,true);
    write_field(0x227a,28,true);
    write_field(0x227a,60,true);
    write_field(0x2279,60,true);
    write_field(0x227a,23,true);
    CHECK(sys_fields_pending());
    write_field(0x2279,24,true);
    write_field(0x227a,60,true);
    CHECK(!sys_fields_pending());
    check_field(0x2279,24);
    check_field(0x227a,60);
    const unsigned removed[] = {0x2212,0x2274,0x2275,0x2276,0x2277};
    for (unsigned k=0; k<sizeof removed/sizeof *removed; ++k) {
        CHECK(OD_read(removed[k],data)==CS_ERR);
        CHECK(od_write(removed[k],data,4)==CS_ERR);
    }
    puts("PASS 38 SDO and 7 internal parameters, widths, boundaries, invalid floats, repeated writes");
}

int main(int argc, char **argv)
{
#ifdef C3_GD
    CHECK(axis_current_cfg.current_limit_a==100 && axis_cfg.hw_overcurrent_a==105);
    CHECK(axis_offline_ident_cfg.current_limit_a==8 && axis_config_valid());
    axis_cfg.hw_overcurrent_a=100;
    CHECK(!axis_config_valid());
    axis_cfg.hw_overcurrent_a=106;
    CHECK(!axis_config_valid());
    axis_cfg.hw_overcurrent_a=105;
#endif
    CHECK(argc==3);
    const uint32_t all = (1u<<PARAM_COUNT)-1;
    if (!strcmp(argv[1],"save-fence")) {
        save_fence((unsigned)atoi(argv[2]));
        return 0;
    }
    if (!strncmp(argv[1],"node-save-",10) || !strncmp(argv[1],"node-load-",10)) {
        const bool load = argv[1][5]=='l';
        const uint8_t id = (uint8_t)atoi(argv[1]+10);
        memset(memory,0xff,sizeof memory);
        if (load) {
            FILE *file = fopen(argv[2],"rb");
            CHECK(file && fread(memory,1,sizeof memory,file)==sizeof memory);
            fclose(file);
        }
        sys_fb.calibrated = sys_params_load();
        uint8_t data[4]={id};
        if (!load) {
            ticks(230,true);
            CHECK(od_write(0x2040,data,1)==CS_W_ACK && sys_params_status.request==1);
            service();
            CHECK(!sys_params_status.failed && !starts);
            save_image(argv[2]);
        } else {
            CHECK(OD_read(0x2040,data)==CS_R_ACK_1 && data[0]==id && node_id==id);
            CHECK(!writes && !erases);
        }
        return 0;
    }
    // 仅对主机测试生成的镜像副本执行。验证旧组字段与新短键可以共存。
    if (!strcmp(argv[1],"overlay") || !strcmp(argv[1],"overlay-load")) {
        FILE *f=fopen(argv[2],"rb");
        CHECK(f && fread(memory,1,sizeof memory,f)==sizeof memory);
        fclose(f);
        sys_fb.calibrated = sys_params_load();
        CHECK(axis_config_valid() && !sys_params_status.failed);
        if (!strcmp(argv[1],"overlay")) {
            ticks(230,true);
            CHECK(axis_idle(&axis_fb) && !enabled);
            write_field(0x2202,373,true);
            save_image(argv[2]);
        } else {
            CHECK(axis_current_cfg.id_bw_hz==373 && !writes && !erases);
        }
        printf("remaining=%08x encoder=%08x\n",
            c3_crc32((const uint8_t *)&axis_current_cfg.iq_bw_hz,
                     sizeof axis_current_cfg - offsetof(axis_current_cfg_t,iq_bw_hz)),
            c3_crc32((const uint8_t *)&axis_encoder_cfg,sizeof axis_encoder_cfg));
        return 0;
    }
    if (!strcmp(argv[1],"one") || !strcmp(argv[1],"one-load")) {
        const bool load = !strcmp(argv[1],"one-load");
        memset(memory,0xff,sizeof memory);
        if (load) {
            FILE *file = fopen(argv[2],"rb");
            CHECK(file && fread(memory,1,sizeof memory,file)==sizeof memory);
            fclose(file);
        }
        const float original_q=axis_current_cfg.iq_bw_hz;
        sys_fb.calibrated = sys_params_load();
        if (load) {
            CHECK(sys_params_status.loaded==(1u<<PARAM_CURRENT));
            CHECK(axis_current_cfg.iq_bw_hz==original_q && axis_current_cfg.id_bw_hz==373);
            puts("PASS isolated first field write, unsaved RAM sibling not persisted");
        } else {
            ticks(230,true);
            axis_current_cfg.iq_bw_hz=451;
            write_field(0x2202,373,true);
            save_image(argv[2]);
        }
        return 0;
    }
    if (!strcmp(argv[1],"draft") || !strcmp(argv[1],"draft-reboot")) {
        bool reboot = !strcmp(argv[1],"draft-reboot");
        memset(memory,0xff,sizeof memory);
        if (reboot) {
            FILE *file=fopen(argv[2],"rb");
            CHECK(file && fread(memory,1,PARAMS_SIZE,file)==PARAMS_SIZE);
            fclose(file);
        }
        sys_fb.calibrated=sys_params_load();
        ticks(230,true);
        if (!reboot) {
            write_field(0x2201,1.25f,true);
            save_image(argv[2]);
        }
        check_field(0x2201,1.25f);
        CHECK(sys_fields_pending() && axis_config_valid() && !enabled);
        CHECK((sys_errors().active & AXIS_FAULT_BIT(AXIS_FAULT_CONFIG)) && !sys_action_ready(SYS_CALIBRATE));
        write_field(0x2201,.8f,true);
        CHECK(!sys_fields_pending() && axis_current_cfg.modulation==.8f);
        CHECK(!(sys_errors().active & AXIS_FAULT_BIT(AXIS_FAULT_CONFIG)));
        puts("PASS persisted OD value isolated until corrected");
        return 0;
    }
    if (!strcmp(argv[1],"fields") || !strcmp(argv[1],"reboot-fields")) {
        parameter_test(argv[2],!strcmp(argv[1],"reboot-fields"));
        return 0;
    }
    if (strcmp(argv[1],"checkpoints")==0) {
        capture_saves(argv[2]);
        return 0;
    }
    if (strcmp(argv[1],"powercut")==0) {
        reboot_snapshot(argv[2]);
        return 0;
    }
    if (strcmp(argv[1], "upload")==0) {
        const unsigned size=(unsigned)atoi(argv[2]);
        CHECK(size>=49 && size<=C3_IMAGE_MAX);
        update_test(size);
        return 0;
    }
    if (strcmp(argv[1], "retry")==0) {
        memset(memory,0xff,sizeof memory);
        sys_fb.calibrated = sys_params_load();
        retry_test();
        return 0;
    }
    if (!strcmp(argv[1],"ram-only") || !strcmp(argv[1],"ram-reboot")) {
        const bool reboot = !strcmp(argv[1],"ram-reboot");
        const uint16_t initial_zero = axis_encoder_cfg.pri_zero;
        memset(memory,0xff,sizeof memory);
        if (reboot) {
            FILE *f=fopen(argv[2],"rb");
            CHECK(f && fread(memory,1,sizeof memory,f)==sizeof memory);
            fclose(f);
        }
        sys_fb.calibrated = sys_params_load();
        ticks(230,true);
        if (reboot) {
            CHECK(axis_current_cfg.modulation==.75f && axis_encoder_cfg.pri_zero==(uint16_t)-101 && sys_fb.calibrated);
            CHECK(!sys_fb.dirty_groups && !writes && !erases);
            puts("PASS zero auto-saved, unrelated RAM edit discarded across restart");
            return 0;
        }
        const float first=.75f, next=.65f, invalid=1.01f;
        CHECK(sys_write_param(&axis_current_cfg.modulation,(const uint8_t *)&first,4));
        CHECK(sys_save_request());
        service();
        CHECK(sys_fb.op[OP_SAVE]==OP_SUCCESS && !sys_fb.dirty_groups);
        const unsigned before=writes;
        CHECK(sys_write_param(&axis_current_cfg.modulation,(const uint8_t *)&next,4));
        CHECK(!sys_write_param(&axis_current_cfg.modulation,(const uint8_t *)&invalid,4));
        CHECK(axis_current_cfg.modulation==next);
        calibrated_fixture();
        CHECK(sys_request(SYS_ZERO));
        service();
        CHECK(axis_encoder_cfg.pri_zero!=initial_zero && writes>before);
        CHECK(sys_fb.dirty_groups==(1u<<PARAM_CURRENT));
        CHECK(!sys_params_status.request && sys_update_permitted());
        save_image(argv[2]);
        return 0;
    }
    if (strcmp(argv[1], "zero-save")==0) {
        memset(memory,0xff,sizeof memory);
        sys_fb.calibrated = sys_params_load();
        zero_test();
        save_image(argv[2]);
        return 0;
    }
    if (strcmp(argv[1], "load")==0 || strcmp(argv[1], "inspect")==0 || strcmp(argv[1], "zero-load")==0) {
        FILE *f=fopen(argv[2], "rb");
        CHECK(f && fread(memory, 1, PARAMS_SIZE, f)==PARAMS_SIZE);
        CHECK(fgetc(f) == EOF && !ferror(f));
        fclose(f);
        static uint8_t old_params[PARAMS_SIZE<65536 ? PARAMS_SIZE : 65536];
        memcpy(old_params,memory,sizeof old_params);
        const uint16_t electrical=axis_encoder_cfg.electrical_zero;
        sys_fb.calibrated = sys_params_load();
        if (strcmp(argv[1], "zero-load")==0) {
            CHECK(sys_fb.calibrated);
            CHECK(sys_params_status.loaded==((1u<<PARAM_COUNT)-1) && !sys_params_status.failed);
            CHECK(axis_encoder_cfg.pri_zero==(uint16_t)-101 && axis_encoder_cfg.sec_zero==201);
            CHECK(axis_encoder_cfg.electrical_zero==electrical);
            ticks(230,true);
            CHECK(axis_fb.state==AXIS_IDLE && !enabled && axis_fb.position_rad==0);
            CHECK(!writes && !erases && !sys_fb.op[OP_SAVE]);
            puts("PASS SDO zero reboot: all groups via SDO, electrical origin unchanged, no writes");
            return 0;
        }
        if (strcmp(argv[1], "inspect")==0) {
            // 只在镜像的内存副本上运行固件加载器，包括 FlashDB 自身的恢复流程。
            printf("first 64 KiB unchanged=%d\n",!memcmp(old_params,memory,sizeof old_params));
            printf("loaded=0x%03x failed=0x%03x valid=%d writes=%u erases=%u node=%u\n",
                (unsigned)sys_params_status.loaded, (unsigned)sys_params_status.failed,
                axis_config_valid(), writes, erases, node_id);
            printf("reverse=%d/%d zero=%u/%u electrical_zero=%u poles=%u gear=%g\n",
                axis_encoder_cfg.pri_reverse, axis_encoder_cfg.sec_reverse,
                axis_encoder_cfg.pri_zero, axis_encoder_cfg.sec_zero, axis_encoder_cfg.electrical_zero,
                axis_encoder_cfg.pole_pairs, axis_encoder_cfg.gear_ratio);
            printf("modulation=%g table=%u limit=%g A hardware=%g A torque_limit=%g Nm cal=%g A ident=%g A\n",
                axis_current_cfg.modulation,axis_encoder_cfg.table.length,
                axis_current_cfg.current_limit_a, axis_cfg.hw_overcurrent_a,
                axis_torque_from_iq(axis_current_cfg.current_limit_a), axis_encoder_calib_cfg.align_current_a,
                axis_offline_ident_cfg.current_limit_a);
            return sys_params_status.failed || !axis_config_valid();
        }
        CHECK(sys_params_status.loaded==all && !sys_params_status.failed);
        CHECK(axis_encoder_cfg.pri_zero==4321 && axis_cfg.hw_overcurrent_a==TEST_BREAK_A);
        CHECK(axis_encoder_cfg.sin2_counts==-99 && axis_encoder_cfg.cos2_counts==18);
        CHECK(axis_encoder_cfg.table.length==64 && axis_encoder_cfg.table.origin==65500);
        for(int j=0;j<64;j++) CHECK(axis_encoder_cfg.table.error_q6[j]==(j-32)*113);
        CHECK(axis_current_cfg.current_limit_a==TEST_LIMIT_A && axis_current_cfg.modulation==.9f);
#ifdef C3_GD
        CHECK(axis_encoder_calib_cfg.align_current_a==20 && axis_offline_ident_cfg.excitation_hz==AXIS_FAST_HZ/20.f);
        CHECK(axis_offline_ident_cfg.current_limit_a==8);
#else
        CHECK(axis_encoder_calib_cfg.align_current_a==4 && axis_offline_ident_cfg.excitation_hz==500);
#endif
        CHECK(axis_torque_from_iq(10)==27 && axis_torque_to_iq(27,20)==10);
        CHECK(axis_resistance_cfg.min_step_a==5 && axis_protection_cfg.motor_trip_c==80);
        CHECK(node_id==17 && axis_cmd.state==AXIS_INIT && axis_config_valid());
        puts("PASS FlashDB reboot: all cfg values, node ID, default disabled");
        return 0;
    }
    CHECK(strcmp(argv[1], "save")==0);
    memset(memory,0xff,sizeof memory);
    CHECK(!sys_params_write_allowed());
    sys_fb.calibrated = sys_params_load();
    CHECK(!sys_params_write_allowed());
    CHECK(!sys_params_status.loaded && !sys_params_status.failed);
    axis_encoder_cfg.pri_zero=4321;
    axis_encoder_cfg.sin2_counts=-99;
    axis_encoder_cfg.cos2_counts=18;
    axis_encoder_cfg.table.length=64;
    axis_encoder_cfg.table.origin=65500;
    for(int j=0;j<64;j++) axis_encoder_cfg.table.error_q6[j]=(j-32)*113;
    axis_cfg.hw_overcurrent_a=TEST_BREAK_A;
    axis_current_cfg.current_limit_a=TEST_LIMIT_A;
    axis_current_cfg.modulation=.9f;
#ifndef C3_GD
    axis_encoder_calib_cfg.align_current_a=4;
    axis_offline_ident_cfg.excitation_hz=500;
#endif
    axis_resistance_cfg.min_step_a=5;
    axis_protection_cfg.motor_trip_c=80;
    axis_torque_cfg.points[1].torque_nm=27;
    CHECK(axis_config_valid());
    ticks(230,true);
    CHECK(axis_fb.state==AXIS_IDLE);
    calibrated_fixture();
    CHECK(sys_request(SYS_ENABLE));
    ticks(6, true);
    CHECK(axis_fb.state==AXIS_MIT && enabled);
    uint8_t data[4]={17};
    CHECK(od_write(0x2040,data,1)==CS_ERR && node_id==1);
    CHECK(!sys_params_request_save(PARAM_NODE_ID));
    unsigned before=writes;
    sys_params_status.request=all;
    service();
    CHECK(!sys_params_status.request && sys_params_status.failed==all && writes==before);
    CHECK(sys_request(SYS_DISABLE));
    service();
    CHECK(sys_params_status.failed==all && writes==before && !sys_params_status.request);
    CHECK(!sys_error_bits(sys_errors())); // Save failure is reported separately.
    sys_params_status.request=all;
    ticks(10, false);
    CHECK(!enabled && sys_params_write_allowed() && writes==before);
    CHECK(!sys_params_request_save(PARAM_ENCODER));
    CHECK(!sys_action_ready(SYS_ENABLE));
    axis_cmd.state=AXIS_MIT; // simulate a rogue writer while the worker is delayed
    ticks(4, false);
    CHECK(!enabled);
    service();
    CHECK(!enabled && starts==1 && writes==before && sys_params_status.failed==all);
    CHECK(sys_request(SYS_DISABLE));
    service();
    CHECK(!sys_params_status.request && writes==before);
    data[0]=17;
    CHECK(od_write(0x2040,data,1)==CS_W_ACK && node_id==17);
    CHECK(sys_params_status.request==(1u<<PARAM_NODE_ID));
    CHECK(sys_params_status.request==1);
    data[0]=19;
    CHECK(od_write(0x2040,data,1)==CS_ERR && node_id==17);
    service();
    sys_params_status.request=all;
    service();
    CHECK(!sys_params_status.request && sys_params_status.saved==all && !sys_params_status.failed);
    check_feedback_fence();
    float mod = 0.85f;
    memcpy(data,&mod,4);
    CHECK(od_write(0x2201,data,4)==CS_W_ACK);
    CHECK(sys_params_status.request == (1u<<PARAM_CURRENT));
    service();
    CHECK(sys_fb.op[OP_SAVE]==OP_SUCCESS && axis_current_cfg.modulation==mod);
    CHECK(OD_read(0x2201,data)==CS_R_ACK_4 && !memcmp(data,&mod,4));
    mod = NAN;
    memcpy(data,&mod,4);
    CHECK(od_write(0x2201,data,4)==CS_ERR && axis_current_cfg.modulation==.85f);
    mod = .9f;
    memcpy(data,&mod,4);
    CHECK(od_write(0x2201,data,4)==CS_W_ACK);
    CHECK(sys_params_status.request == (1u<<PARAM_CURRENT));
    service();
    before=writes;
    sys_params_status.request=all;
    service();
    CHECK(writes==before && sys_params_status.saved==all);
    axis_encoder_cfg.sec_teeth=0;
    CHECK(sys_params_request_save(PARAM_ENCODER));
    service();
    CHECK(writes==before && sys_params_status.failed==(1u<<PARAM_ENCODER));
    axis_encoder_cfg.sec_teeth=25;
    CHECK(sys_params_request_save(PARAM_ENCODER));
    service();
    CHECK(!sys_params_status.failed);
    // 任务期间保存必须立即拒绝。
    CHECK(sys_request(SYS_CALIBRATE));
    ticks(6, true);
    CHECK(enabled && axis_fb.state==AXIS_ENCODER_CALIB);
    CHECK(!sys_params_request_save(PARAM_NODE_ID));
    node_id=18;
    service();
    CHECK(enabled && writes==before && !sys_params_status.request);
    CHECK(sys_request(SYS_DISABLE));
    service();
    CHECK(!enabled && writes==before && axis_fb.task_status==AXIS_TASK_INTERRUPTED);
    service();
    CHECK(writes==before);
    CHECK(sys_params_request_save(PARAM_NODE_ID));
    inject_request=true;
    ticks(30, true);
    CHECK(writes>before && !inject_request);
    CHECK(!sys_params_status.request && sys_params_status.saved==1);
    puts("PASS main-task grant, delayed worker, calibration and concurrent request");
    before=writes;
    calibrated_fixture();
    CHECK(sys_request(SYS_IDENTIFY));
    ticks(6, true);
    CHECK(enabled && axis_fb.state==AXIS_OFFLINE_IDENT);
    CHECK(!sys_params_request_save(PARAM_NODE_ID));
    service();
    CHECK(enabled && writes==before);
    CHECK(sys_request(SYS_DISABLE));
    service();
    ticks(45, true);
    CHECK(!enabled && writes==before && !sys_params_status.request);
    axis_cmd.state=(axis_state_t)255;
    ++axis_cmd.sequence;
    service();
    CHECK((axis_fb.state == AXIS_IDLE && axis_fb.fault_latched) && !enabled && !sys_params_write_allowed());
    enabled=true;
    enabled=false;
    CHECK(!sys_params_request_save(PARAM_NODE_ID));
    service();
    CHECK(!sys_params_write_allowed() && !sys_params_status.request);
    CHECK(sys_request(SYS_CLEAR));
    service();
    CHECK(axis_fb.state==AXIS_INIT && !sys_params_write_allowed());
    CHECK(!sys_params_request_save(PARAM_NODE_ID));
    ticks(230,true);
    CHECK(axis_fb.state==AXIS_IDLE && !sys_params_status.request);
    puts("PASS save interlocks during faults and reset");
    // 超过分区容量，检查回收后其他键仍在，且未访问参数区以外的地址。
    unsigned initial=erases;
    for (unsigned i=0; i<2*PARAMS_SIZE/64 && erases==initial; ++i) {
        node_id=(uint16_t)(1+i%100);
        CHECK(sys_params_request_save(PARAM_NODE_ID));
        service();
        CHECK(sys_params_status.saved==1 && !sys_params_status.failed);
    }
    CHECK(erases>initial);
    node_id=17;
    CHECK(sys_params_request_save(PARAM_NODE_ID));
    service();
    save_image(argv[2]);
    printf("PASS FlashDB mask, interlock, unchanged, invalid config, GC (%u erases)\n",erases-initial);
}
