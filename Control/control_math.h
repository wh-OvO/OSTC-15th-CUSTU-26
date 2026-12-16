/**
 * @file control_math.h
 * @brief Small, allocation-free float helpers shared by control modules.
 */
#ifndef CONTROL_MATH_H
#define CONTROL_MATH_H

#include "control_config.h"
#include <math.h>

/** Clamp v into [lo, hi]. Callers pass lo <= hi. */
static inline float ctrl_clampf(float v, float lo, float hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

/** Magnitude clamp: return v truncated to [-limit, +limit]. */
static inline float ctrl_sym_clampf(float v, float limit)
{
    float a = fabsf(limit);
    return ctrl_clampf(v, -a, a);
}

/** Wrap an angle in radians to [-pi, +pi). Non-finite input maps to zero. */
static inline float wrap_pi(float angle)
{
    float w;
    if (!isfinite(angle)) {
        return 0.0f;
    }
    w = fmodf(angle + CTRL_PI, CTRL_TWO_PI);
    if (w < 0.0f) {
        w += CTRL_TWO_PI;
    }
    w -= CTRL_PI;
    if (w >= CTRL_PI) {
        w = -CTRL_PI;
    }
    if (w <= -CTRL_PI) {
        w = -CTRL_PI;
    }
    return w;
}

/** Sanitize a single float input; non-finite values become fallback. */
static inline float ctrl_finite_or(float v, float fallback)
{
    return isfinite(v) ? v : fallback;
}

#endif /* CONTROL_MATH_H */
