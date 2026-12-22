// Host only. Reuse the same simulated ADC, PWM, rotor sensors and storage as C3 tests.
#define PDO_SIM
#include "pdo_test.c"
#include "com_can.c"

static com_can_frame_t tx;
static bool ready;
static uint32_t tick_count;
static bool collect(com_can_frame_t *f) { tx=*f; ready=true; return true; }
static void noop(void) {}
const com_can_ops_t com_can_ops={noop,collect};
QueueHandle_t xQueueCreateStatic(unsigned a,unsigned b,void*c,StaticQueue_t*q)
{ (void)a;(void)b;(void)c;return q; }
int xQueueReset(QueueHandle_t q) { (void)q;return pdPASS; }
int xQueueSendFromISR(QueueHandle_t q,const void*f,int*w)
{ (void)q;(void)f;(void)w;return 0; }
int xQueueReceive(QueueHandle_t q,void*f,unsigned t)
{ (void)q;(void)f;(void)t;return 0; }

API int exchange_fd(unsigned address,const uint8_t *data,unsigned size,uint8_t *reply)
{
    ready=false;
    if (address<=0x7ff && canfd_len_to_dlc(size)!=0xff) {
        com_can_frame_t frame={.can_id=address,.dlc=canfd_len_to_dlc(size)};
        memcpy(frame.data,data,size);
        if (can_rx_matches(address,com_can_node())) sys_can_rx_isr(tick_count);
        parse_frame(&frame,com_can_node());
    } else if (waiting_iap && update_pdo_result(&pending_iap)) {
        waiting_iap=false;
        send_reply(&pending_iap);
    }
    if (!ready) return -1;
    unsigned len=canfd_dlc_to_len(tx.dlc);
    if (len>64) return -1;
    memcpy(reply,tx.data,len);
    return (tx.can_id<<8)|len;
}

API int snapshot_iap(void *stage,void *record,unsigned n)
{
    if (n>C3_IMAGE_MAX || !c3_request_valid(update_port.request)) return 0;
    memcpy(stage,update_port.stage,n);
    memcpy(record,update_port.request,sizeof(c3_request_t));
    return 1;
}

static double shaft, speed, sensor, load, setpoint;
static int mode;
static double stiction, coulomb, viscous, friction;
#define RATIO (16.0*24.0)
#define TAU 6.283185307179586
API void power_on(int offset)
{
    bus=48;
    plant_rs=.0458f;
    com_can_init();
    sim_init();
    // Simulation fixture only: positive offset advances estimated electrical angle.
    axis_encoder_cfg.electrical_zero=(uint16_t)(axis_encoder_cfg.electrical_zero-offset);
}
API void configure(int m,double target,double volts,double motor,double board,double winding,double fs,double fc,double b)
{
    mode=m; setpoint=target;
    stiction=fs; coulomb=fc; viscous=b;
    bus=volts; temp=motor; driver_delta=board-motor;
    plant_rs=.0458f*(1+(winding-25)/259.5);
}

// Two inertias on a rigid output shaft. Positive sensor torque drives the bench.
static void mechanics(void)
{
    const double jm=.18, jb=.32;
    const double drive=enabled ? iq : 0;
    double acc=0;
    if (mode==4 || mode==3) {
        speed=mode==4 ? setpoint*TAU/60 : 0;
        // An ideal lock takes the entire reaction at zero speed.
        friction=speed ? viscous*speed+copysign(coulomb,speed) : 0;
        load=.2*speed+friction-drive;
    } else {
        load=0;
        if (mode==1) load=-setpoint*tanh(speed/.12);
        if (mode==2) load=fmax(-500,fmin(500,12*(setpoint*TAU/60-speed)));
        const double applied=drive+load-.2*speed;
        if (!speed && fabs(applied)<=stiction) {
            friction=applied;
        } else {
            friction=viscous*speed+copysign(coulomb,speed ? speed : applied);
            acc=(applied-friction)/(jm+jb);
            const double next=speed+acc*dt;
            // Resolve a zero crossing before deciding breakaway on the next tick.
            if (speed*next<0) {
                acc=-speed/dt;
                friction=applied-(jm+jb)*acc;
                speed=0;
            } else speed=next;
        }
    }
    sensor=jb*acc+.2*speed-load;
    shaft+=speed*dt;
    theta=(float)remainder(shaft*RATIO,TAU*16*25);
    omega=(float)(speed*RATIO);
}

extern void mock_boot_tick(void);
API void tick_ms(double *out)
{
    // Simulate the reset of the CAN endpoint; the mechanical bench keeps running.
    if (sys_node_restart_due()) {
        com_can_init();
    }
    sys_can_tick(++tick_count);
    sys_loop();
    mock_boot_tick();
    double sum=0;
    for (unsigned j=0;j<AXIS_FAST_HZ/AXIS_SLOW_HZ;j++) {
        const bool setup=axis_cmd.state==AXIS_ENCODER_CALIB || axis_cmd.state==AXIS_OFFLINE_IDENT ||
                         axis_fb.state==AXIS_ENCODER_CALIB || axis_fb.state==AXIS_OFFLINE_IDENT;
        locked=!setup;
        plant();
        if (!setup) mechanics();
        else { sensor=load=friction=0; speed=omega/RATIO; }
        axis_fast_loop();
        if (j+1==AXIS_FAST_HZ/AXIS_SLOW_HZ && enabled && axis_fb.state==AXIS_ENCODER_CALIB) {
            theta+=remainderf(axis_encoder_calib_output.theta_e*(AXIS_TWO_PI_F/65536.0f)-theta,AXIS_TWO_PI_F);
            speed=omega=0;
        }
        if (setup) shaft+=remainder(theta/RATIO-shaft,TAU*25/24);
        sum+=sensor;
    }
    out[0]=shaft;
    out[1]=speed;
    out[2]=sum/(AXIS_FAST_HZ/AXIS_SLOW_HZ);
    out[3]=load;
    out[4]=enabled;
    out[5]=sys_error_bits(sys_errors());
    out[6]=axis_fb.winding.valid ? axis_fb.winding.winding_c : NAN;
    out[7]=iq;
    out[8]=axis_fb.state;
    out[9]=id;
    out[10]=friction;
}
