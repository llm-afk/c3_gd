// PLECS Standalone DLL block. Simulation only. One C3 current loop per DLL.
#include <math.h>
#include <stddef.h>
#include <stdatomic.h>
#include "axis_current_loop.h"
#ifdef PLECS_SDK
#include "DllHeader.h"
#else
// Public ABI documented for PLECS 5.0.
struct SimulationSizes { int numInputs,numOutputs,numStates,numParameters; };
struct SimulationState {
    const double *inputs;
    double *outputs, *states;
    const double *parameters;
    double time;
    const char *errorMessage;
    void *userData;
};
#endif
#define API __declspec(dllexport)
static atomic_flag busy=ATOMIC_FLAG_INIT;
static char owner;
static double last;

API void plecsSetSizes(struct SimulationSizes *s)
{
    s->numInputs=8;
    s->numOutputs=5;
    s->numStates=0;
    s->numParameters=1;
}

API void plecsStart(struct SimulationState *s)
{
    s->userData=NULL;
    if(atomic_flag_test_and_set(&busy)){
        s->errorMessage="C3 uses static state. Use one DLL instance per process.";
        return;
    }
    s->userData=&owner;
    last=NAN;
    axis_current_loop_init();
}

API void plecsOutput(struct SimulationState *s)
{
    const double *x=s->inputs;
    double *y=s->outputs;
    if(s->userData!=&owner){s->errorMessage="C3 not initialized";return;}
    for(int i=0;i<8;i++)
        if(!isfinite(x[i]) || fabs(x[i])>1e8){s->errorMessage="Bad input";return;}
    if(!isfinite(s->parameters[0]) || !isfinite(s->time) || x[3]<=0){
        s->errorMessage="Invalid electrical bias, time or DC link";return;
    }
    if(isfinite(last) && fabs(s->time-last-axis_current_cfg.period_s)>1e-9){
        s->errorMessage="C3 expects one discrete step every 50 us";return;
    }
    last=s->time;
    double turns=remainder(x[4]/6.283185307179586+s->parameters[0]/360.,1.);
    axis_current_fb=(axis_current_fb_t){
        .current={x[0],x[1],x[2]}, .vbus_v=x[3],
        .theta_e=(uint16_t)lround(turns*65536), .omega_e_rad_s=x[5]};
    axis_current_cmd=(axis_current_cmd_t){x[6],x[7]};
    axis_current_loop();
    y[0]=axis_current_output.duty_a;
    y[1]=axis_current_output.duty_b;
    y[2]=axis_current_output.duty_c;
    y[3]=axis_current_measured_a.d;
    y[4]=axis_current_measured_a.q;
}

API void plecsTerminate(struct SimulationState *s)
{
    if(s->userData==&owner){
        s->userData=NULL;
        atomic_flag_clear(&busy);
    }
}
