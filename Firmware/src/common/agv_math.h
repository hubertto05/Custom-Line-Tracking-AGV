/**
 * @file agv_math.h
 * @brief Tiny inline helpers (float only, no double promotion).
 */
#ifndef AGV_MATH_H
#define AGV_MATH_H

#include <stdint.h>

#define AGV_PI_F 3.14159265f

static inline float agv_clampf(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static inline float agv_absf(float v)
{
    return (v < 0.0f) ? -v : v;
}

static inline float agv_signf(float v)
{
    return (v < 0.0f) ? -1.0f : 1.0f;
}

/** Move @p cur toward @p target by at most @p step (step >= 0). */
static inline float agv_slew(float cur, float target, float step)
{
    if (target > cur + step) {
        return cur + step;
    }
    if (target < cur - step) {
        return cur - step;
    }
    return target;
}

/** Wheel speed conversions: v = n * pi * D / 60. */
static inline float agv_rpm_to_mps(float rpm, float wheel_d_m)
{
    return rpm * AGV_PI_F * wheel_d_m / 60.0f;
}

static inline float agv_mps_to_rpm(float mps, float wheel_d_m)
{
    return mps * 60.0f / (AGV_PI_F * wheel_d_m);
}

#endif /* AGV_MATH_H */
