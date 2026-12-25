#ifdef C3_GD
#include "gd32c10x.h"
#include "gd_board.h"
#else
#include "n32h47x_48x_cfg.h"
#endif
#include "SEGGER_RTT.h"
#include "FreeRTOS.h"
#include "task.h"
#include "sys_led.h"
#include "com_can.h"
#include "sys_params.h"
#include "sys_control.h"
#include "sys_update.h"
#include "axis.h"
#ifdef C3_BENCH_RTT
#include "bench_rtt.h"
#endif

_Static_assert(configTICK_RATE_HZ == AXIS_SLOW_HZ, "observer period must match system task");

#ifdef GD_CONSOLE
#include "gd32c10x_rcu.h"
volatile uint32_t gd_dog_feeds;
static void start_watchdog(void){
    volatile uint32_t *w=(volatile uint32_t *)FWDGT_BASE;
    RCU_RSTSCK |= RCU_RSTSCK_IRC40KEN | RCU_RSTSCK_RSTFC;
    for(unsigned n=0;!(RCU_RSTSCK & RCU_RSTSCK_IRC40KSTB);n++)
        if(n>=1000000u)Platform_RtosFail();
    w[0]=0x5555; w[1]=3; w[2]=624; // IRC40K / 32, nominal 500 ms
    for(unsigned n=0;w[3]&3u;n++)
        if(n>=1000000u)Platform_RtosFail();
    if((w[1]&7u)!=3 || (w[2]&4095u)!=624)Platform_RtosFail();
    w[0]=0; w[0]=0xaaaa; w[0]=0xcccc; w[0]=0xaaaa;
}
static void service_watchdog(void){
    static unsigned last, ticks;
    if(++ticks<10)return;
    ticks=0;
    unsigned seq=gd_diag[0],stage=gd_stage;
    if((stage==3 && seq!=last) ||
       (stage>=4 && stage<=7 && !axis_ops.read_pwm_state())){
        *(volatile uint32_t *)FWDGT_BASE=0xaaaa;
        ++gd_dog_feeds;
    }
    last=seq;
}
#endif

static void main_task(void *argument)
{
    (void)argument;
#ifdef GD_CONSOLE
    start_watchdog();
#endif
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        taskENTER_CRITICAL();
        sys_can_tick(xTaskGetTickCount());
        taskEXIT_CRITICAL();
#ifdef C3_GD
#ifdef GD_CONSOLE
        // After flash stalls, two kernel ticks can arrive less than one
        // ADC period apart. Only idle IAP may wait, never fabricate freshness.
        static unsigned published_seq;
        if (sys_update_state()!=UPDATE_IDLE && gd_stage==3 && !axis_ops.read_pwm_state() &&
            gd_diag[0]==published_seq) {
            unsigned start=DWT->CYCCNT;
            for(unsigned i=0; i<4000 && gd_diag[0]==published_seq &&
                DWT->CYCCNT-start<18000u; ++i) __NOP();
        }
#endif
        gd_check_sampling();
        sys_led_tick(xTaskGetTickCount());
#endif
        sys_loop();
#ifdef GD_CONSOLE
        service_watchdog();
        published_seq=gd_diag[0];
#endif
#ifdef C3_BENCH_RTT
        bench_sample();
#endif
        if ((sys_node_restart_due() || sys_update_restart_due()) && !axis_ops.read_pwm_state()) NVIC_SystemReset();

        if (xTaskDelayUntil(&wake, 1u) == pdFALSE) {
            // 擦写引起长停顿时不补跑过期的慢环。
            wake = xTaskGetTickCount();
        }
    }
}

typedef struct {
    TaskFunction_t run;
    const char *name;
    StackType_t *stack;
    unsigned depth;
    unsigned priority;
} task_config_t;

static void create_tasks(void)
{
    static StackType_t main_stack[512];
#ifndef C3_GD
    static StackType_t led_stack[configMINIMAL_STACK_SIZE];
#endif
    static StackType_t params_stack[512];
    static StackType_t can_stack[384];

#define TASK(fn, stack, priority) {fn, #fn, stack, sizeof(stack) / sizeof(stack[0]), priority}
    static const task_config_t tasks[] = {
        TASK(main_task,       main_stack,   3),
#ifndef C3_GD
        TASK(sys_led_task,    led_stack,    1),
#endif
        TASK(sys_params_task, params_stack, 1),
        TASK(com_can_task,    can_stack,    2),
    };
#undef TASK

    enum { TASK_COUNT = sizeof(tasks) / sizeof(tasks[0]) };
    static StaticTask_t control[TASK_COUNT];

    for (unsigned i = 0; i < TASK_COUNT; ++i) {
        const task_config_t *t = &tasks[i];
        TaskHandle_t handle = xTaskCreateStatic(t->run, t->name, t->depth, NULL,
                                                tskIDLE_PRIORITY + t->priority, t->stack, &control[i]);
        configASSERT(handle != NULL);
    }
}

int main(void)
{
    SEGGER_RTT_Init();
#ifdef C3_BENCH_RTT
    bench_trace_init();
#endif
    sys_fb.calibrated = sys_params_load();

    com_can_init();
    Peripherals_Init();

    create_tasks();
    vTaskStartScheduler();
    Platform_RtosFail();
    return 1;
}
