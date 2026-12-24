#ifndef AXIS_TIMING_H
#define AXIS_TIMING_H

#ifdef C3_GD
#define AXIS_FAST_HZ 10000u
#else
#define AXIS_FAST_HZ 20000u
#endif
#define AXIS_SLOW_HZ 1000u
#define AXIS_FAST_DT (1.0f / AXIS_FAST_HZ)
#define AXIS_SLOW_DT (1.0f / AXIS_SLOW_HZ)

#endif
