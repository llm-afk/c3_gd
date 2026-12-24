// Synthetic shaft positions are independent of the firmware's recovery algorithm.
#include "../platform/encoder_input.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

// A synthetic synchronous source. The second layout tests dispatch and
// validity only. Its artificial phase offset is not a physical sensor model.
static uint16_t primary, secondary;
static unsigned missing, reads;

static bool board_read_secondary(uint16_t *raw)
{
    reads |= 4;
    if (missing & 4) return false;
    *raw = secondary;
    return true;
}

#if C3_ENCODER_LAYOUT == C3_PRIMARY_SINGLE
static bool board_read_primary(uint16_t *raw)
{
    reads |= 1;
    if (missing & 1) return false;
    *raw = primary;
    return true;
}
#else
static bool board_read_offaxis_a(uint16_t *raw)
{
    reads |= 1;
    if (missing & 1) return false;
    *raw = (uint16_t)(primary + 137);
    return true;
}

static bool board_read_offaxis_b(uint16_t *raw)
{
    reads |= 2;
    if (missing & 2) return false;
    *raw = (uint16_t)(primary - 137);
    return true;
}

static bool synthetic_fuse(uint16_t a, uint16_t b, uint16_t *raw)
{
    reads |= 8;
    assert((uint16_t)(a-b) == 274);
    if (missing&8) return false;
    *raw = (uint16_t)(a-137);
    return true;
}
#endif

static void read_angles(uint16_t pri, uint16_t sec)
{
    primary = pri;
    secondary = sec;
    reads = 0;
    encoder_input_read(&axis_encoder_fb);
#if C3_ENCODER_LAYOUT == C3_PRIMARY_OFFAXIS_PAIR
    axis_pair_t pair=axis_encoder_fb.pair;
    assert(pair.fresh==((~missing)&3) && pair.usable==pair.fresh);
    assert(!axis_resolve_pair(&axis_encoder_fb));
    if (pair.fresh&1) assert(pair.a==(uint16_t)(pri+137));
    if (pair.fresh&2) assert(pair.b==(uint16_t)(pri-137));
    axis_encoder_fb.pri_valid=pair.usable==3 && synthetic_fuse(pair.a,pair.b,&axis_encoder_fb.pri_raw);
#endif
}

static void test_acquisition(void)
{
    const bool pair = C3_ENCODER_LAYOUT == C3_PRIMARY_OFFAXIS_PAIR;
    for (unsigned mask = 0; mask < 16; ++mask) {
        missing = 0;
        read_angles(65535, 1);
        assert(axis_encoder_fb.pri_valid && axis_encoder_fb.sec_valid);
        missing = mask;
        read_angles(0, 65535);
        const bool pri_ok = !(mask & (pair ? 11 : 1));
        assert(reads == (pair ? ((mask & 3) ? 7 : 15) : 5));
        assert(axis_encoder_fb.pri_valid == pri_ok);
        assert(axis_encoder_fb.sec_valid == !(mask & 4));
        assert(axis_encoder_fb.pri_raw == (pri_ok ? 0 : 65535));
        assert(axis_encoder_fb.sec_raw == ((mask & 4) ? 1 : 65535));
    }
    missing = 0;
    read_angles(1, 2);
    assert(axis_encoder_fb.pri_valid && axis_encoder_fb.sec_valid);
    printf("PASS encoder layout %d, fresh primary and secondary, wrap and recovery\n",
           C3_ENCODER_LAYOUT);
}

static void sense(int counts, int aux_noise)
{
    const axis_encoder_cfg_t *c = &axis_encoder_cfg;
    const int aux = (int)lround((double)counts * c->pri_teeth / c->sec_teeth);
    const uint16_t p = (uint16_t)(counts + c->pri_zero);
    const uint16_t s = (uint16_t)(aux + aux_noise + c->sec_zero);
    read_angles(c->pri_reverse ? (uint16_t)-p : p, c->sec_reverse ? (uint16_t)-s : s);
}

static float radians(int counts)
{
    return counts * AXIS_TWO_PI_F / (65536.f * axis_encoder_cfg.gear_ratio);
}

static void verify(int counts)
{
    assert(fabsf(axis_encoder_output.position_rad - radians(counts)) < 0.00001f);
    const int raw = counts + axis_encoder_cfg.pri_zero;
    assert(axis_encoder_output.theta_e ==
        (uint16_t)((raw - axis_encoder_cfg.electrical_zero) * axis_encoder_cfg.pole_pairs));
}

// 旧版逐圈搜索作为独立参考。精确半格时保留扫描最先遇到的圈号。
static int64_t reference(uint16_t pri, uint16_t sec)
{
    const unsigned a = axis_encoder_cfg.pri_teeth, b = axis_encoder_cfg.sec_teeth;
    unsigned divisor = a < b ? a : b;
    while (a % divisor || b % divisor) --divisor;
    const int64_t p = a/divisor, q = b/divisor, period = q * 65536;
    int64_t best = period, position = 0;
    for (int64_t candidate = pri; candidate < period; candidate += 65536) {
        int64_t error = candidate * p % period - sec * q;
        if (error < 0) error = -error;
        if (error > period/2) error = period - error;
        if (error < best) {
            best = error;
            position = candidate;
        }
    }
    return position >= period/2 ? position - period : position;
}

static void compare_recovery(unsigned a, unsigned b, unsigned cases)
{
    axis_encoder_cfg_t *c = &axis_encoder_cfg;
    c->pri_teeth = a;
    c->sec_teeth = b;
    uint32_t seed = (a<<16) | b;
    for (unsigned i=0; i<cases; ++i) {
        seed = 1664525u*seed + 1013904223u;
        const uint16_t pri = i==0 ? 32768 : i==1 ? 0 : (uint16_t)seed;
        const uint16_t sec = i==0 ? 0 : i==1 ? 32768 : seed >> 16;
        c->pri_reverse = i & 1;
        c->sec_reverse = i & 2;
        const uint16_t raw = (uint16_t)(pri + c->pri_zero);
        const uint16_t aux = (uint16_t)(sec + c->sec_zero);
        axis_encoder_fb = (axis_encoder_fb_t){
            .pri_raw=c->pri_reverse ? (uint16_t)-raw : raw, .sec_raw=c->sec_reverse ? (uint16_t)-aux : aux, .pri_valid=true, .sec_valid=true
        };
        axis_encoder_init();
        const int64_t pos = reference(pri,sec);
        assert(axis_encoder_output.position_rad == (float)pos * (AXIS_TWO_PI_F/65536.f/c->gear_ratio));
    }
}

int main(void)
{
    test_acquisition();
    axis_encoder_cfg_t *c = &axis_encoder_cfg;
    assert(c->gear_ratio == 24 && c->pri_teeth == 24 && c->sec_teeth == 25);
    // Gear ratio, encoder tooth pair, repeat period in motor turns, pole pairs.
    const int cases[][5] = {{24,24,25,25,16},{25,24,25,25,16},{12,12,13,13,7},
                            {10,20,22,11,5},{36,35,36,36,20},{30,24,25,25,9}};
    unsigned checked = 0;
    for (unsigned k=0; k<sizeof cases/sizeof cases[0]; ++k) {
        c->gear_ratio=cases[k][0];
        c->pri_teeth=cases[k][1];
        c->sec_teeth=cases[k][2];
        const int period=cases[k][3]*65536;
        c->pole_pairs=cases[k][4];
        for (int dir=0; dir<4; ++dir) {
            c->pri_reverse=dir&1;
            c->sec_reverse=dir&2;
            for (int n=-period/2; n<period/2; n+=997) {
                sense(n, (checked%2 ? 600 : -600));
                axis_encoder_init();
                assert(axis_encoder_position_consistent());
                verify(n);
                ++checked;
            }
            sense(period/2-1,0);
            axis_encoder_init();
            verify(period/2-1);
            sense(period/2,0);
            axis_encoder_init();
            verify(-period/2);
            // Continuous tracking crosses the cold-start ambiguity boundary in both directions.
            int n=0;
            sense(0,0);
            axis_encoder_init();
            for (int sign=1; sign>=-1; sign-=2) {
                for (int j=0; j<12000; ++j) {
                    n+=sign*213;
                    sense(n,0);
                    axis_encoder_loop();
                    verify(n);
                }
                assert(fabsf(axis_encoder_output.speed_rad_s - radians(sign*213)/c->period_s)<0.005f);
            }
            sense(0,0);
            axis_encoder_init();
            sense(0,65536/cases[k][3]);
            assert(!axis_encoder_position_consistent());
            axis_encoder_fb.sec_valid=false;
            assert(!axis_encoder_position_consistent());
        }
    }
    // Stable bias beyond half a tooth interval can fool repeated self-checks.
    c->gear_ratio=24;
    c->pole_pairs=16;
    sense(0,1310);
    axis_encoder_init();
    verify(0);
    sense(0,1311);
    axis_encoder_init();
    assert(axis_encoder_position_consistent());
    assert(fabsf(fabsf(axis_encoder_output.position_rad)-AXIS_TWO_PI_F/24)<1e-5f);
    for (unsigned a=1; a<=64; ++a)
        for (unsigned b=1; b<=64; ++b) compare_recovery(a,b,32);
    const unsigned pairs[][2] = {{1,65535},{65535,1},{24,65521},{65521,24},{65535,65535},
                                 {65534,65535},{65535,65534},{46368,28657},{32768,49152}};
    for (unsigned i=0; i<sizeof pairs/sizeof pairs[0]; ++i)
        compare_recovery(pairs[i][0],pairs[i][1],128);
    puts("PASS dual-encoder recovery matches exhaustive search, ties and 16-bit tooth counts");
    printf("PASS %u cold starts, 6 geometries, wraps, direction, PLL, alias boundary and stable bias\n",checked);
}
