#include "axis_encoder_pair.h"
#include <math.h>

// 每方向重复使用同一个采样区。扫角时只搬三份原码，静置时每拍做一行回归。
typedef struct { uint16_t pri, sec, ref; } sample_t;
typedef struct { float x[4], error; } mean_t;
static sample_t samples[PAIR_MAX_TURNS][PAIR_BINS];
static mean_t means[2][PAIR_BINS];
static float normal[4][5], coeff[2][4];
static float energy, rhs[4];

void axis_pair_sample(unsigned turn, unsigned bin, uint16_t raw, uint16_t sec, uint16_t ref)
{
    samples[turn][bin] = (sample_t){raw, sec, ref};
}

// 同方向、同给定角跨圈去均值，同时消去主轴表和正反向各自的跟随偏差。
static void add_sample(unsigned n, unsigned bin, int sign, uint16_t start, bool backward)
{
    const sample_t s = samples[n][bin];
    const uint16_t pri = (uint16_t)(sign * s.pri);
    const float error = (int)(uint16_t)(pri - sign * start - s.ref + 32768) - 32768;
    mean_t *m = &means[backward][bin];
    float x[4];
    axis_encoder_basis(pri, s.sec, x);
    if (!n) {
        for (unsigned j = 0; j < 4; j++) m->x[j] = x[j];
        m->error = error;
        return;
    }
    const float inv = 1.f / (n + 1);
    const float dy = error - m->error;
    m->error += dy * inv;
    for (unsigned j = 0; j < 4; j++) {
        x[j] -= m->x[j];
        m->x[j] += x[j] * inv;
    }
    const float weight = n * inv;
    energy += weight * dy * dy;
    for (unsigned j = 0; j < 4; j++) {
        const float w = weight * x[j];
        for (unsigned k = 0; k < 4; k++) normal[j][k] += w * x[k];
        normal[j][4] += w * dy;
    }
}

bool axis_pair_step(unsigned tick, unsigned turns, int sign, uint16_t start, bool backward)
{
    if (!tick) {
        for (unsigned j = 0; j < 4; j++)
            for (unsigned k = 0; k < 5; k++) normal[j][k] = 0;
        energy = 0;
    }
    const unsigned count = turns * PAIR_BINS;
    if (tick < count) {
        add_sample(tick / PAIR_BINS, tick % PAIR_BINS, sign, start, backward);
        return true;
    }
    // 正定正规方程按主元逐行消元。相对角覆盖不足或副轴不动时拒绝结果。
    const unsigned step = tick - count;
    const unsigned j = step / 4;
    const unsigned row = (step % 4 + j) % 4;
    if (!step)
        for (unsigned i = 0; i < 4; i++) rhs[i] = normal[i][4];
    if (row == j) {
        const float pivot = normal[j][j];
        if (!(pivot > .0003f * count)) return false;
        for (unsigned k = j; k < 5; k++) normal[j][k] /= pivot;
    } else {
        const float scale = normal[row][j];
        for (unsigned k = j; k < 5; k++) normal[row][k] -= scale * normal[j][k];
    }
    if (step + 1 == PAIR_SOLVE_TICKS) {
        float residual = energy;
        for (unsigned i = 0; i < 4; i++) {
            coeff[backward][i] = normal[i][4];
            residual -= rhs[i] * normal[i][4];
        }
        if (!(residual < count * 16.f * 16.f)) return false;
    }
    return true;
}

bool axis_pair_result(int16_t q6[4])
{
    float mismatch = 0;
    for (unsigned i = 0; i < 4; i++) {
        const float d = coeff[0][i] - coeff[1][i];
        const float q = 32.f * (coeff[0][i] + coeff[1][i]);
        if (!(fabsf(q) < 32767.f)) return false;
        mismatch += d * d;
        q6[i] = (int16_t)(q + (q >= 0 ? .5f : -.5f));
    }
    return mismatch <= 36.41f * 36.41f;
}

float axis_pair_residual(unsigned bin, const int16_t q6[4])
{
    const mean_t *a = &means[0][bin], *b = &means[1][bin];
    float sum = a->error + b->error;
    for (unsigned j = 0; j < 4; j++) sum -= (a->x[j] + b->x[j]) * q6[j] / 64.f;
    return .5f * sum;
}
