#ifdef GD_CONSOLE
#include "gd_ab_calib.inc"
#else
#include "axis_encoder_calib.h"
#include "axis_misc.h"
#include "axis_counts.h"
#include "axis_encoder_pair.h"
#include <math.h>
#include "axis_trace.h"

axis_trace_t cal_trace;
_Atomic unsigned cal_points[CAL_SAMPLES];
_Static_assert(PAIR_BINS == 256 && AXIS_ENCODER_POINTS == 64, "trace format");

axis_encoder_calib_cmd_t axis_encoder_calib_cmd;
axis_encoder_calib_fb_t axis_encoder_calib_fb;
axis_encoder_calib_output_t axis_encoder_calib_output;

enum {
    N = PAIR_BINS,
    HARMONICS = 16,
    TERMS_PER_TICK = 4,
    GROUPS = HARMONICS / TERMS_PER_TICK,
    PROJECT_END = N + GROUPS * N,
    TABLE_END = PROJECT_END + GROUPS * AXIS_ENCODER_POINTS,
};

// Direction is resolved by half an electrical turn. With >=3 pole pairs
// only the first ceil(N/6) bins can contain direction-ambiguous samples.
// Once both sweeps finish, each bin's count can be replaced by its mean.
enum { AMBIGUOUS = (N+5)/6 };
static struct {
    int64_t sum[N], reverse[AMBIGUOUS];
    union { unsigned hits; float mean; } bin[N];
    float dc;
    float sine[HARMONICS], cosine[HARMONICS], value;
    axis_encoder_table_t table;
} lut;
typedef struct {
    float mean, sin2, cos2;
} fit_t;
static struct {
    enum { RAMP, ALIGN, FORWARD, HOLD, BACKWARD, RETURN } phase;
    unsigned tick, ramp, settle, sweep, count, revolution;
    uint16_t origin, start, sample[N], ref[N];
    int sign, sum;
    fit_t fit[2];
} scan;

static unsigned published_points;
static void publish_scan(unsigned error)
{
    unsigned direction = scan.sign < 0 ? 32 : scan.sign > 0 ? 16 : 0;
    trace_publish(&cal_trace, published_points, scan.phase | direction, error);
}

static int delta(uint16_t a, uint16_t b)
{
    return (int)(uint16_t)(a - b + 32768) - 32768;
}

void axis_encoder_calib_init(void)
{
    scan.phase = RAMP;
    published_points = 0;
    scan.tick = scan.count = scan.revolution = 0;
    scan.sign = 0;
    scan.fit[0] = scan.fit[1] = (fit_t){0};
    axis_encoder_calib_output = (axis_encoder_calib_output_t){0};
}

unsigned axis_encoder_calib_duration_ms(const axis_encoder_calib_cfg_t *c)
{
    if (!(c->scan_rad_s > 0 && c->settle_s > 0 && c->ramp_s > 0)) return 0;
    if (c->pair_turns && (c->pair_turns < 3 || c->pair_turns > PAIR_MAX_TURNS)) return 0;
    if (c->skip_order && (c->skip_order < 3 || c->skip_order > HARMONICS)) return 0;
    const int turns = c->pair_turns ? c->pair_turns : 1;
    // 由轨迹计算完成时间，100 ms 余量用于预装、关桥和取整。
    float ms = 1000.f * (c->ramp_s + 3 * c->settle_s + 2 * turns * AXIS_TWO_PI_F * c->pole_pairs / c->scan_rad_s);
    return ms > 0 && ms < 214748000.f ? (unsigned)ms + 100u : 0;
}

unsigned axis_encoder_calib_timeout_ms(void)
{
    return axis_encoder_calib_duration_ms(&axis_encoder_calib_cfg);
}

bool axis_encoder_calib_valid(const axis_encoder_calib_cfg_t *c)
{
    if (!(c->period_s > 0 && c->scan_rad_s > 0 && c->pole_pairs >= 3 &&
          c->align_current_a > 0 && isfinite(c->align_current_a))) return false;

    const float ramp = c->ramp_s / c->period_s;
    const float settle = c->settle_s / c->period_s;
    const float sweep = AXIS_TWO_PI_F * c->pole_pairs / (c->scan_rad_s * c->period_s);
    const unsigned fit = c->pair_turns ? c->pair_turns * N + PAIR_SOLVE_TICKS + 1 : 0;
    return ramp >= 2 && ramp < 4294967296.f && settle >= TABLE_END + fit && settle < 4294967296.f &&
           sweep >= 64.0f * c->pole_pairs && sweep >= 4 * N && sweep < 4294967296.f &&
           axis_encoder_calib_duration_ms(c);
}

static void fail(axis_encoder_calib_error_t error)
{
    publish_scan(error);
    axis_encoder_calib_output = (axis_encoder_calib_output_t){
        .state = AXIS_ENCODER_CALIB_FAILED,
        .error = error,
    };
}

// 每个静置周期分摊计算，一拍处理一个等间隔机械角样本。
static void accumulate(fit_t *f, unsigned i)
{
    const uint16_t ref = scan.ref[i];
    const int error = delta(scan.sign * (scan.sample[i] - scan.start), ref);
    const axis_sincos_t sc = axis_sincos((uint16_t)(2 * (scan.sign * scan.start + ref)));
    f->mean += error * (1.0f / N);
    f->sin2 += error * (2.0f / N) * sc.sin;
    f->cos2 += error * (2.0f / N) * sc.cos;
}

// 以给定机械角分箱，正反扫在同一角度区间内合并，抵消方向性跟随偏差。
static void collect(uint16_t raw, int ref)
{
    const unsigned i = (uint16_t)ref >> 8;
    const int d = raw - scan.start;
    if (i < AMBIGUOUS) {
        lut.sum[i] += delta(d, ref);
        lut.reverse[i] += delta(-d, ref);
    } else {
        lut.sum[i] += delta(scan.sign * d, ref);
    }
    lut.bin[i].hits++;
}

// 反扫后的静置期分摊傅里叶投影与重建，每拍最多四项。只生成最终 64 个节点。
static bool build_table(unsigned k)
{
    if (k <= N) {
        unsigned i = k - 1;
        if (i == 0) {
            lut.dc = 0;
            lut.table.origin = (uint16_t)(scan.sign * scan.start + 128);
            lut.table.length = 0;
        }
        if (axis_encoder_calib_cfg.pair_turns) {
            lut.bin[i].mean = axis_pair_residual(i, lut.table.pair_q6);
        } else {
            if (!lut.bin[i].hits) return false;
            lut.bin[i].mean = axis_count_float(scan.sign < 0 && i < AMBIGUOUS ? lut.reverse[i] : lut.sum[i]) / lut.bin[i].hits;
        }
        lut.dc += lut.bin[i].mean / N;
        return true;
    }
    const bool project = k <= PROJECT_END;
    const unsigned step = k - 1 - (project ? N : PROJECT_END);
    const unsigned i = step / GROUPS;
    const unsigned first = (step % GROUPS) * TERMS_PER_TICK;
    const unsigned angle = lut.table.origin + i * (project ? 256u : 1024u);
    if (!project && !first) lut.value = 0;
    for (unsigned h = first; h < first + TERMS_PER_TICK; h++) {
        // 电流相关项不固化到静态主表。保留直流零点、二阶校验和双角系数。
        if (h + 1 == axis_encoder_calib_cfg.skip_order) continue;
        const axis_sincos_t v = axis_sincos((uint16_t)(angle * (h + 1)));
        if (project) {
            if (!i) lut.sine[h] = lut.cosine[h] = 0;
            const float e = (lut.bin[i].mean - lut.dc) * (2.0f / N);
            lut.sine[h] += v.sin * e;
            lut.cosine[h] += v.cos * e;
        } else {
            lut.value += lut.sine[h] * v.sin + lut.cosine[h] * v.cos;
        }
    }
    if (!project && first + TERMS_PER_TICK == HARMONICS) {
        const float q = lut.value * 64.0f;
        if (!(fabsf(q) < 32767.0f)) return false;
        lut.table.error_q6[i] = (int16_t)(q + (q >= 0 ? .5f : -.5f));
        atomic_store_explicit(&cal_points[2*N+i], (uint16_t)lut.table.error_q6[i], memory_order_relaxed);
        published_points = 2*N+i+1;
        publish_scan(0);
        if (k == TABLE_END) {
            lut.table.length = AXIS_ENCODER_POINTS;
            return axis_encoder_table_valid(&lut.table, axis_encoder_calib_cfg.pole_pairs);
        }
    }
    return true;
}

static void finish(void)
{
    const fit_t a = scan.fit[0], b = scan.fit[1];
    float s = (a.sin2 + b.sin2) * .5f, c = (a.cos2 + b.cos2) * .5f;
    float ds = a.sin2 - b.sin2, dc = a.cos2 - b.cos2;
    if (axis_encoder_calib_cfg.pair_turns) {
        s = lut.sine[1];
        c = lut.cosine[1];
    }
    // 拒绝正反扫差异超过 0.2 机械度，或修正量超过 15 电角度。
    const float limit = 65536.0f / (24 * axis_encoder_calib_cfg.pole_pairs);
    if (ds * ds + dc * dc > 36.41f * 36.41f || s * s + c * c > limit * limit) {
        fail(AXIS_CALIB_FIT_ERROR);
        return;
    }
    const bool paired = axis_encoder_calib_cfg.pair_turns != 0;
    const float offset = paired ? lut.dc : (a.mean + b.mean) * .5f;
    const int zero = scan.sign * scan.start + (int)(offset + (offset >= 0 ? .5f : -.5f));
    axis_encoder_calib_output = (axis_encoder_calib_output_t){
        .state = AXIS_ENCODER_CALIB_DONE,
        .result =
            {
                .pri_reverse = scan.sign < 0,
                .electrical_zero = (uint16_t)zero,
                .sin2_counts = s,
                .cos2_counts = c,
                .table = lut.table,
            },
    };
}

void axis_encoder_calib_loop(void)
{
    const axis_encoder_calib_cfg_t *c = &axis_encoder_calib_cfg;
    axis_encoder_calib_output_t *out = &axis_encoder_calib_output;
    if (!axis_encoder_calib_cmd.run) {
        axis_encoder_calib_init();
        return;
    }
    if (out->state == AXIS_ENCODER_CALIB_IDLE) {
        if (!axis_encoder_calib_valid(c)) {
            fail(AXIS_CALIB_BAD_CONFIG);
            return;
        }
        for (unsigned j=0; j<4; j++) lut.table.pair_q6[j] = 0;
        scan.settle = (unsigned)(c->settle_s / c->period_s);
        scan.ramp = (unsigned)(c->ramp_s / c->period_s);
        scan.sweep = (unsigned)(AXIS_TWO_PI_F * c->pole_pairs / (c->scan_rad_s * c->period_s));
        out->state = AXIS_ENCODER_CALIB_RUNNING;
    }
    if (out->state != AXIS_ENCODER_CALIB_RUNNING) return;
    if (!axis_encoder_calib_fb.pri_valid || (c->pair_turns && !axis_encoder_calib_fb.sec_valid)) {
        fail(AXIS_CALIB_BAD_FRAME);
        return;
    }
    const uint16_t raw = axis_encoder_calib_fb.pri_raw;
    const float pitch = 65536.0f / c->pole_pairs;
    const unsigned k = ++scan.tick;
    out->id = c->align_current_a;
    out->theta_e = 0;
    out->omega_e_rad_s = 0;
    if (scan.phase == FORWARD || scan.phase == BACKWARD) {
        const int dir = scan.phase == FORWARD ? 1 : -1;
        const float turn = (float)k / scan.sweep;
        const int ref = dir * (int)(turn * 65536.f + .5f);
        out->theta_e = axis_advance_angle(0, dir * turn * c->pole_pairs);
        out->omega_e_rad_s = dir * c->scan_rad_s;
        if (!scan.sign && ref >= .5f * pitch) {
            int d = delta(raw, scan.start);
            scan.sign = d < 0 ? -1 : 1;
        }
        if (!c->pair_turns) collect(raw, ref);
        if (scan.sign && fabsf((float)delta(scan.sign * (raw - scan.start), ref)) > .30f * pitch) {
            fail(AXIS_CALIB_TRAVEL_ERROR);
            return;
        }
        if (scan.count < N && turn * (2 * N) >= 2 * scan.count + 1) {
            if (c->pair_turns) {
                const unsigned bin = dir > 0 ? scan.count : N - 1 - scan.count;
                axis_pair_sample(scan.revolution, bin, raw, axis_encoder_calib_fb.sec_raw, (uint16_t)ref);
            } else {
                scan.ref[scan.count] = (uint16_t)ref;
                scan.sample[scan.count] = raw;
            }
            // Keep first mechanical turn in each direction, in acquisition order.
            if (!scan.revolution) {
                int d = raw - scan.start;
                unsigned pair = (uint16_t)(d-ref) | ((unsigned)(uint16_t)(-d-ref) << 16);
                atomic_store_explicit(&cal_points[published_points++], pair, memory_order_relaxed);
                publish_scan(0);
            }
            scan.count++;
        }
        if (k < scan.sweep) return;
        if (scan.count != N) {
            fail(AXIS_CALIB_FIT_ERROR);
            return;
        }
        if (++scan.revolution < c->pair_turns) {
            scan.count = scan.tick = 0;
            return;
        }
        scan.revolution = 0;
        scan.phase = dir > 0 ? HOLD : RETURN;
    } else {
        // 连续 S 曲线，起止斜率均为零，达到目标后再计静置时间。
        if (scan.phase == RAMP) {
            const float t = (float)k / scan.ramp;
            out->id *= t * t * (3.f - 2.f * t);
            if (k == scan.ramp) {
                scan.phase = ALIGN;
                publish_scan(0);
                scan.tick = 0;
            }
            return;
        }
        if (scan.phase == ALIGN && k <= N) {
            lut.sum[k - 1] = 0;
            if (k <= AMBIGUOUS) lut.reverse[k - 1] = 0;
            lut.bin[k - 1].hits = 0;
        }
        unsigned table_tick = k;
        if (scan.phase != ALIGN && c->pair_turns) {
            const unsigned work = c->pair_turns * N + PAIR_SOLVE_TICKS;
            if (k <= work) {
                if (!axis_pair_step(k - 1, c->pair_turns, scan.sign, scan.start, scan.phase == RETURN))
                    fail(AXIS_CALIB_FIT_ERROR);
                return;
            }
            if (k == work + 1) {
                if (scan.phase == RETURN && !axis_pair_result(lut.table.pair_q6)) fail(AXIS_CALIB_FIT_ERROR);
                return;
            }
            table_tick -= work + 1;
        }
        if (scan.phase == RETURN && table_tick <= TABLE_END && !build_table(table_tick)) {
            fail(AXIS_CALIB_FIT_ERROR);
            return;
        }
        if (!c->pair_turns && scan.phase != ALIGN && k <= N) accumulate(&scan.fit[scan.phase == RETURN], k - 1);
        if (k == scan.settle - N + 1) {
            scan.origin = raw;
            scan.sum = 0;
        }
        if (k > scan.settle - N) scan.sum += delta(raw, scan.origin);
        if (k < scan.settle) return;
        const uint16_t mean = (uint16_t)(scan.origin + scan.sum / N);
        if (scan.phase == ALIGN) {
            scan.start = mean;
            scan.phase = FORWARD;
        } else if (fabsf((float)delta(mean, scan.start)) > .10f * pitch) {
            fail(AXIS_CALIB_RETURN_ERROR);
            return;
        } else if (scan.phase == HOLD) scan.phase = BACKWARD;
        else finish();
    }
    scan.count = scan.tick = 0;
    publish_scan(axis_encoder_calib_output.error);
}

#endif
