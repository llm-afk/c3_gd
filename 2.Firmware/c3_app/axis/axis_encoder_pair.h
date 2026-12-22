#pragma once

#include "axis_encoder_table.h"

enum { PAIR_BINS = 256, PAIR_SOLVE_TICKS = 16 };
#ifdef C3_GD
// The old paired gear fit is not the fusion of two off-axis sensors.
enum { PAIR_MAX_TURNS = 0 };
static inline void axis_pair_sample(unsigned t,unsigned i,uint16_t a,uint16_t b,uint16_t r)
{ (void)t; (void)i; (void)a; (void)b; (void)r; }
static inline bool axis_pair_step(unsigned t,unsigned n,int s,uint16_t a,bool b)
{ (void)t; (void)n; (void)s; (void)a; (void)b; return false; }
static inline bool axis_pair_result(int16_t q[4]) { (void)q; return false; }
static inline float axis_pair_residual(unsigned i,const int16_t q[4]) { (void)i; (void)q; return 0; }
#else
enum { PAIR_MAX_TURNS = 8 };

void axis_pair_sample(unsigned turn, unsigned bin, uint16_t raw, uint16_t sec, uint16_t ref);
bool axis_pair_step(unsigned tick, unsigned turns, int sign, uint16_t start, bool backward);
bool axis_pair_result(int16_t q6[4]);
float axis_pair_residual(unsigned bin, const int16_t q6[4]);

#endif
