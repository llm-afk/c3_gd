#include "axis_torque.h"
#include "axis_misc.h"
#include <math.h>

bool axis_torque_valid(void)
{
    const axis_torque_point_t *p = axis_torque_cfg.points;
    const unsigned n = axis_torque_cfg.count;
    if (n < 2 || n > AXIS_TORQUE_POINTS || p[0].iq_a != 0 || p[0].torque_nm != 0)
        return false;
    for (unsigned i = 1; i < n; ++i) {
        if (!isfinite(p[i].iq_a) || !isfinite(p[i].torque_nm) ||
            !(p[i].iq_a > p[i-1].iq_a && p[i].torque_nm > p[i-1].torque_nm))
            return false;
    }
    return true;
}

// 同一条单调曲线正反查找。负半轴镜像，超出标定区间沿末段外推。
static float lookup(float input, bool inverse)
{
    const unsigned n = axis_torque_cfg.count;
    if (!isfinite(input) || n < 2 || n > AXIS_TORQUE_POINTS) return NAN;
    const axis_torque_point_t *p = axis_torque_cfg.points;
    const float x = fabsf(input);
    unsigned lo = 0, hi = n - 1;
    while (hi - lo > 1) {
        const unsigned mid = (lo + hi) / 2;
        if (x < (inverse ? p[mid].torque_nm : p[mid].iq_a)) hi = mid;
        else lo = mid;
    }
    const float x0 = inverse ? p[lo].torque_nm : p[lo].iq_a;
    const float x1 = inverse ? p[hi].torque_nm : p[hi].iq_a;
    const float y0 = inverse ? p[lo].iq_a : p[lo].torque_nm;
    const float y1 = inverse ? p[hi].iq_a : p[hi].torque_nm;
    if (!(x1 > x0 && y1 > y0)) return NAN;
    return copysignf(y0 + (x - x0) * ((y1 - y0) / (x1 - x0)), input);
}

float axis_torque_from_iq(float iq_a)
{
    return lookup(iq_a, false);
}

float axis_torque_to_iq(float torque_nm, float limit_a)
{
    const float iq = lookup(torque_nm, true);
    if (!isfinite(iq) || !isfinite(limit_a) || limit_a < 0) return NAN;
    return axis_clamp(iq, -limit_a, limit_a);
}
