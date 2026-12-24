// No device access. Actual GD CAN dispatcher, System, fast loop and estimator.
#define PDO_SIM
#include "pdo_test.c"
#include "task.h"
#include "gd_offset.h"
#include "kth_window.h"
#include "gd_console_ident.h"
#include "axis_trace.h"
#include "axis_joint.h"
#undef xTaskNotifyWait
#define xTaskNotifyWait(a,b,c,t) ((void)(t))
#define xTaskNotifyFromISR(a,b,c,w) (*(w)=1)
#define pdFALSE 0
#include "com_can.c"

volatile kth_window_t gd_kth_window;
volatile uint32_t gd_diag[19],gd_stage=3,gd_gate_failure;
void gd_offset_select(bool spare){(void)spare;}
bool gd_pair_read(axis_phase_current_t *out,axis_rebuild_t missing)
{ (void)missing; current(out); return true; }
static com_can_frame_t response;
static bool received;
static bool tx(com_can_frame_t *f){response=*f; received=true;return true;}
const com_can_ops_t com_can_ops={NULL,tx};
static unsigned ms;
static void advance(unsigned count)
{
    for(unsigned m=0;m<count;m++) {
        sys_can_tick(++ms);
        sys_loop();
        for(unsigned k=0;k<10;k++) {
            if(enabled){
                // Same 10-pair model and inverter as flux_plant.c.
                float alpha=bus*(2*duty.duty_a-duty.duty_b-duty.duty_c)/3;
                float beta=bus*(duty.duty_b-duty.duty_c)*AXIS_INV_SQRT3_F;
                for(int j=0;j<8;j++){
                    float cs=cosf(theta),sn=sinf(theta),loss=.19f/fmaxf(.2f,hypotf(id,iq));
                    float dd=(alpha*cs+beta*sn-(.1205f+loss)*id+omega*.000147f*iq)/.000137f;
                    float dq=(beta*cs-alpha*sn-(.1205f+loss)*iq-omega*(.005f+.000137f*id))/.000147f;
                    omega+=.000125f*(15*(.005f-.00001f*id)*iq-.0003f*omega-.003f*tanhf(omega*2))/.0003f;
                    theta+=.0000125f*omega;
                    id+=.0000125f*dd; iq+=.0000125f*dq;
                }
            }
            axis_fast_loop();
        }
        complete_config();
        if(waiting_iap && update_pdo_result(&pending_iap)){
            waiting_iap=false;
            send_reply(&pending_iap);
        }
    }
}
static void send_frame(com_can_frame_t f){
    sys_can_rx_isr(ms);
    received=false;
    parse_frame(&f,1);
    if(!received) advance(2);
    CHECK(received);
}
static unsigned sdo(unsigned index,unsigned cs,unsigned v){
    com_can_frame_t f={.can_id=0x601,.dlc=8,.data={cs,index,index>>8,0}};
    memcpy(f.data+4,&v,4);send_frame(f);
    CHECK(response.can_id==0x581 && response.data[1]==(uint8_t)index && response.data[2]==index>>8);
    if(cs!=CS_R) return response.data[0];
    CHECK(response.data[0]!=CS_ERR);
    memcpy(&v,response.data+4,4);return v;
}
#define READ(i) sdo(i,CS_R,0)
static void issue_cmd(unsigned op,unsigned state){
    CHECK(sdo(0x2002,CS_W_2,op)==CS_W_ACK);
    CHECK((READ(0x211e)&65535)==(OP_QUEUED<<8|op));
    advance(5);
    CHECK((READ(0x211e)&65535)==(state<<8|op));
}
static float real_word(unsigned v){float x;memcpy(&x,&v,4);return x;}
static unsigned iap(unsigned cs,unsigned op,unsigned value,const unsigned char *data,unsigned ack){
    com_can_frame_t f={.can_id=0x681,.dlc=data?15:8,.data={cs,0x50,0x1f,op}};
    memcpy(f.data+4,&value,4);
    if(data) memcpy(f.data+8,data,56);
    send_frame(f);
    CHECK(!enabled && response.can_id==0x501 && response.data[0]==ack && response.data[3]==op);
    memcpy(&value,response.data+4,4);
    return value;
}

static void check_iap(const char *file){
    static unsigned char image[C3_IMAGE_MAX+56];
    FILE *f=fopen(file,"rb"); CHECK(f);
    unsigned n=fread(image,1,sizeof image,f); fclose(f);
    CHECK(n>64 && n<=C3_IMAGE_MAX);
    unsigned crc;memcpy(&crc,image+n-4,4);
    CHECK(iap(CS_W_4,UPDATE_BEGIN,n,NULL,CS_W_ACK)==0);
    CHECK(iap(CS_R,0,0,NULL,CS_R_ACK_4)==UPDATE_RECEIVING);
    issue_cmd(SYS_ENABLE,OP_REJECTED);
    issue_cmd(SYS_IDENTIFY,OP_REJECTED);
    CHECK(iap(UPDATE_DATA_CS,UPDATE_BLOCK,0,image,CS_W_ACK)==56);
    iap(UPDATE_DATA_CS,UPDATE_BLOCK,0,image,CS_ERR);
    iap(CS_W_1,UPDATE_ABORT,1,NULL,CS_W_ACK);
    CHECK(sys_update_state()==UPDATE_IDLE);
    advance(8);
    iap(CS_W_4,UPDATE_BEGIN,n,NULL,CS_W_ACK);
    advance(5010);
    CHECK(sys_update_state()==UPDATE_IDLE && !enabled);
    advance(10);
    for(unsigned pass=0;pass<2;pass++){
        iap(CS_W_4,UPDATE_BEGIN,n,NULL,CS_W_ACK);
        for(unsigned offset=0;offset<n;offset+=56)
            CHECK(iap(UPDATE_DATA_CS,UPDATE_BLOCK,offset,image+offset,CS_W_ACK)==(offset+56<n?offset+56:n));
        CHECK(!memcmp(update_port.stage,image,n));
        iap(CS_W_4,UPDATE_COMMIT,crc^(!pass),NULL,pass?CS_W_ACK:CS_ERR);
        CHECK(sys_update_state()==(pass?UPDATE_RESTART:UPDATE_IDLE));
        if(!pass) advance(10);
    }
    CHECK(!enabled && c3_request_valid(update_port.request));
    puts("PASS CAN IAP full image, duplicate, abort, timeout, bad CRC, retry, restart marker");
}
int main(int argc,char **argv){
    CHECK(argc==3);
    bus=33; bad_encoder=true;
    com_can_init();advance(350);
    CHECK(!enabled && axis_fb.state==AXIS_IDLE && READ(0x2504)==4096);
    CHECK(real_word(READ(0x2200))==100 && real_word(READ(0x2201))==.9f);
    CHECK(real_word(READ(0x2279))==20 && real_word(READ(0x227a))==70);
    CHECK(READ(0x2250)==10 && !READ(0x2118));
    send_frame((com_can_frame_t){.can_id=0x101,.dlc=canfd_len_to_dlc(16)});
    CHECK(response.can_id==0x191 && canfd_dlc_to_len(response.dlc)==20 && response.data[17]==16);
    issue_cmd(SYS_ENABLE,OP_REJECTED);
    issue_cmd(SYS_CALIBRATE,OP_REJECTED);
    CHECK(!enabled && !starts);
    const float initial_kt=1.5f*10*.0054385f*30.25f;
    CHECK(fabsf(real_word(READ(0x2508))-initial_kt)<1e-5f);
    unsigned old=READ(0x2300);
    issue_cmd(SYS_IDENTIFY,OP_RUNNING);
    CHECK(enabled);
    FILE *out=fopen(argv[1],"wb");CHECK(out);
    unsigned pos=0;
    for(unsigned m=0;m<750;m++){
        send_frame((com_can_frame_t){.can_id=0x401,.dlc=4,.data={2,2,pos,pos>>8}});
        CHECK(response.can_id==0x381 && response.dlc==15 && response.data[15]==40);
        fwrite(response.data,1,64,out);
        pos+=response.data[7];
        if(response.data[4]!=1) break;
        advance(4);
    }
    fclose(out);
    CHECK(!enabled && pos==640 && READ(0x2103)==OP_SUCCESS && (READ(0x211e)&65535)==0x2f2);
    CHECK(READ(0x2300)==old && sys_params_status.saved==0);
    CHECK(fabsf(real_word(READ(0x2508))-initial_kt)<1e-5f);
    for(unsigned i=0;i<4;i++){
        unsigned raw=READ(0x2118+i);
        printf("%g ",real_word(raw));
        CHECK(sdo(0x2300+i,CS_W_4,raw)==CS_W_ACK && READ(0x2300+i)==raw);
        advance(6);
    }
    CHECK(fabsf(real_word(READ(0x211b))-.005f)<.0002f);
    unsigned prior=READ(0x211b);
    const float kt=initial_kt;
    CHECK(fabsf(real_word(READ(0x2508))-kt)<1e-5f);
    for(int i=-5;i<=5;i++) {
        CHECK(fabsf(axis_torque_to_iq(i*kt,100)-i)<1e-5f);
        CHECK(fabsf(axis_torque_from_iq(i)-i*kt)<1e-5f);
    }
    CHECK(axis_torque_to_iq(200*kt,80)==80 && axis_torque_to_iq(-200*kt,80)==-80);
    injected=(axis_phase_current_t){0,1.7320508f,-1.7320508f};
    advance(5);
    CHECK(fabsf(axis_fb.iq_measured_a-2)<.001f);
    com_can_frame_t mit={.can_id=0x101,.dlc=canfd_len_to_dlc(16)};
    float target=-3*kt;
    memcpy(mit.data+8,&target,4);
    send_frame(mit);
    float reported;
    memcpy(&reported,response.data+8,4);
    CHECK(fabsf(reported-2*kt)<.001f && fabsf(axis_torque_to_iq(axis_cmd.mit.torque_nm,100)+3)<.001f);
    injected=(axis_phase_current_t){0};
    send_frame((com_can_frame_t){.can_id=0x101,.dlc=canfd_len_to_dlc(16)});
    advance(5);
    for(unsigned j=1;j<axis_torque_cfg.count;j++){
        float amps=axis_torque_cfg.points[j].iq_a;
        CHECK(fabsf(axis_torque_from_iq(amps)-kt*amps)<.0001f);
        CHECK(fabsf(axis_torque_to_iq(-kt*amps,100)+amps)<.0001f);
    }
    printf("Fixed LUT Kt %.6f Nm/A after flux write\n",real_word(READ(0x2508)));
    issue_cmd(SYS_IDENTIFY,OP_RUNNING);
    advance(125);
    CHECK(!enabled && READ(0x2103)==OP_FAILED && READ(0x211b)==prior);
    issue_cmd(SYS_IDENTIFY,OP_RUNNING);
    issue_cmd(SYS_DISABLE,OP_SUCCESS);
    CHECK(!enabled && READ(0x2103)==OP_INTERRUPTED);
    for (unsigned i=0;i<4;i++) {
        const float volts[]={20,70,19,71};
        unsigned cause=21+(i&1);
        unsigned mask=4096u|(1u<<cause);
        bus=volts[i];advance(4);
        CHECK(!enabled && READ(0x2504)==mask && READ(0x2505)==mask);
        CHECK(sys_errors().primary==cause && !sys_update_idle());
        issue_cmd(SYS_CLEAR,OP_REJECTED);
        bus=33;advance(5);
        CHECK(READ(0x2504)==4096 && READ(0x2505)==mask);
        issue_cmd(SYS_CLEAR,OP_RUNNING);advance(350);
        CHECK(!enabled && READ(0x2504)==4096 && READ(0x2505)==4096);
    }
    puts("PASS bus thresholds 20/70, directional bits, IAP lockout and clear");
    CHECK(real_word(READ(0x2251))==30.25f);
    CHECK(READ(0x2253)==30 && READ(0x2254)==23 && READ(0x2256)==1);
    CHECK(READ(0x211f)==15 && READ(0x2120)==(123u|(456u<<16)));
    unsigned raw_c=READ(0x2121);
    issue_cmd(SYS_ZERO,OP_SUCCESS);
    advance(15);
    CHECK((READ(0x211d)>>16)==(uint16_t)-raw_c && READ(0x2258)==(uint16_t)-raw_c);
    CHECK(!enabled && fabsf(axis_fb.position_rad)<.001f && READ(0x2104)==OP_SUCCESS);
    axis_joint_reset();
    advance(8);
    CHECK((READ(0x211f)&8) && fabsf(axis_fb.position_rad)<.001f);
    issue_cmd(SYS_DISABLE,OP_SUCCESS);
    issue_cmd(SYS_DISABLE,OP_SUCCESS);
    CHECK(!enabled);
    advance(1010);
    CHECK(sys_error_bits(sys_errors())&AXIS_FAULT_BIT(AXIS_FAULT_CAN_TIMEOUT));
    send_frame((com_can_frame_t){.can_id=0x301,.dlc=0});
    CHECK(response.can_id==0x281 && !(sys_error_bits(sys_errors())&AXIS_FAULT_BIT(AXIS_FAULT_CAN_TIMEOUT)));
    CHECK(!enabled);
    gd_stage=4;CHECK(READ(0x2504)&(1u<<23));
    axis_joint_reset();
    axis_encoder_cfg.sec_zero=0;
    for(int i=0;i<16;i++){
        axis_encoder_fb.sec_raw=100;
        axis_encoder_fb.sec_valid=true;
        axis_joint_step();
    }
    float scale=AXIS_TWO_PI_F*23/30/65536;
    CHECK(fabsf(axis_encoder_output.position_rad+100*scale)<1e-5f);
    for(int i=1;i<=2048;i++){
        axis_encoder_fb.sec_raw=(uint16_t)(100-128*i);
        axis_encoder_fb.sec_valid=true;
        axis_joint_step();
        CHECK(fabsf(axis_encoder_output.position_rad-(128*i-100)*scale)<1e-4f);
        if (i==512) { // one negative C turn -> +276 degrees at output
            float degrees=(axis_encoder_output.position_rad+100*scale)*360/AXIS_TWO_PI_F;
            CHECK(fabsf(degrees-276.f)<.001f);
        }
    }
    float last=axis_encoder_output.position_rad;
    axis_encoder_fb.sec_raw=32868;
    axis_joint_step();
    CHECK(!axis_encoder_fb.sec_valid && last==axis_encoder_output.position_rad);
    axis_encoder_fb.sec_valid=true;
    axis_encoder_fb.sec_raw=100;
    axis_joint_step();
    CHECK(axis_encoder_fb.sec_valid && last==axis_encoder_output.position_rad);
    for(int i=0;i<32;i++){
        axis_encoder_fb.sec_valid=false;
        axis_joint_step();
    }
    axis_encoder_fb.sec_valid=true;
    axis_joint_step();
    CHECK(!axis_encoder_fb.sec_valid && last==axis_encoder_output.position_rad);
    float gear=20;
    unsigned bits;
    memcpy(&bits,&gear,4);
    CHECK(sdo(0x2251,CS_W_4,bits)==CS_W_ACK);
    advance(10);
    CHECK(fabsf(real_word(READ(0x2508))-kt)<1e-5f);
    CHECK(sdo(0x2250,CS_W_2,12)==CS_W_ACK);
    advance(10);
    CHECK(fabsf(real_word(READ(0x2508))-kt)<1e-5f);
    puts("PASS GD Kt / gear / pole pairs / signed torque and Iq clamp");
    // Host only. Feed signed electrical speed directly into the actual PI.
    // Zero error isolates the back EMF term from the current controller.
    float fluxes[]={real_word(prior),.00525f};
    for(unsigned i=0;i<2;i++){
        memcpy(&bits,&fluxes[i],4);
        if(i){
            CHECK(sdo(0x2303,CS_W_4,bits)==CS_W_ACK);
            advance(10);
        }
        CHECK(READ(0x2303)==bits && fabsf(real_word(READ(0x2508))-kt)<1e-5f);
        for(int dir=-1;dir<=1;dir++){
            float w=dir*1000.f;
            axis_current_loop_init();
            axis_current_cmd=(axis_current_cmd_t){0};
            axis_current_fb=(axis_current_fb_t){.omega_e_rad_s=w,.vbus_v=33.f};
            axis_current_loop();
            CHECK(fabsf(axis_current_voltage_v.d)<1e-6f);
            CHECK(fabsf(axis_current_voltage_v.q-w*fluxes[i])<1e-5f);
        }
        printf("PASS signed EMF at 1000 rad/s: %.6f V, Kt %.6f\n",axis_current_voltage_v.q,kt);
    }
    CHECK(!enabled);
    gd_stage=3;
    axis_joint_reset();
    advance(350);
    check_iap(argv[2]);
    puts("PASS GD CAN / SDO / trace / manual write / disconnect / disable / alarms");
}

