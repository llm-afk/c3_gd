#include <assert.h>
#include <limits.h>
#include <stdio.h>
#include <string.h>
#include "com_can.h"
#include "sys_led.h"
#include "gd_ntc.h"

static unsigned wakes, waits;
static bool lit;
static void on(void) { lit=true; }
static void off(void) { lit=false; }
const sys_led_ops_t sys_led_ops={on,off};
uint16_t com_can_node(void) {return 2;}

static void notify(TaskHandle_t task,BaseType_t *wake)
{
    assert(task && wake);
    *wake=1;
    wakes++;
}
static void wait_for_frame(TickType_t timeout);
#define xTaskNotifyFromISR(task,value,action,wake) notify(task,wake)
#define xTaskNotifyWait(a,b,c,timeout) wait_for_frame(timeout)
#include "gd_rx.h"
static gd_rx_t fifo;
static void wait_for_frame(TickType_t timeout)
{
    waits++;
    if (timeout==portMAX_DELAY) {
        BaseType_t wake=0;
        com_can_frame_t frame={.can_id=123};
        assert(gd_rx_push(&fifo,&frame,&wake) && wake);
    }
}

int main(void)
{
    fifo.owner=&fifo;
    fifo.head=fifo.tail=UINT_MAX-3;
    com_can_frame_t tx={0},rx;
    BaseType_t wake=0;
    for(unsigned i=0;i<RX_QUEUE_DEPTH;i++) {
        tx.can_id=i;
        memset(tx.data,i,64);
        assert(gd_rx_push(&fifo,&tx,&wake));
    }
    assert(wakes==1 && !gd_rx_push(&fifo,&tx,&wake));
    for(unsigned i=0;i<RX_QUEUE_DEPTH;i++) {
        assert(gd_rx_pop(&fifo,&rx,1) && rx.can_id==i);
        for(unsigned j=0;j<64;j++) assert(rx.data[j]==i);
    }
    assert(!waits && !gd_rx_pop(&fifo,&rx,1));
    assert(gd_rx_pop(&fifo,&rx,portMAX_DELAY) && rx.can_id==123);
    assert(gd_rx_push(&fifo,&tx,&wake));
    gd_rx_flush(&fifo);
    assert(!gd_rx_pop(&fifo,&rx,1));
    sys_led_tick(UINT32_MAX-20);
    assert(lit);
    sys_led_tick(158);
    assert(lit);
    sys_led_tick(159);
    assert(!lit);
    sys_led_request_state(SYS_LED_ERR);
    sys_led_tick(160);
    assert(lit);
    sys_led_tick(210);
    assert(!lit);
    assert(fabsf(gd_motor_temp(2117,10000)-23.4794f)<.001f);
    assert(fabsf(gd_driver_temp(2139)-22.9753f)<.001f);
    double worst=0;
    for (unsigned i=0;i<4096;i++) {
        float t=gd_driver_temp(i);
        float motor=gd_motor_temp(i,10000);
        if (i<16 || i>4079) assert(isnan(motor));
        else {
            double temp=1./(1./298.15+log(i/(4095.-i))/3950.)-273.15;
            assert(fabs(motor-temp)<.001);
        }
        if (i<16 || i>4079) {assert(isnan(t)); continue;}
        double ref=1./(1./298.15+log(i/(4095.-i))/3900.)-273.15;
        assert(isfinite(t));
        double err=fabs(t-ref);
        if(err>worst) worst=err;
    }
    assert(worst<0.001);
    printf("PASS GD FIFO wrap/overflow/flush, LED tick wrap, 4096 NTC codes, max delta %.7f C\n",worst);
}
