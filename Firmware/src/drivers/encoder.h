/**
 * @file encoder.h
 * @brief Quadrature counter bookkeeping (wrap-safe delta, sign, totals).
 */
#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>

typedef struct {
    uint16_t last_raw;
    int32_t total_counts; /**< signed, + = robot forward */
    int16_t delta_counts; /**< last period */
    int8_t sign;          /**< +1/-1 */
} encoder_t;

void encoder_reset(encoder_t *enc, uint16_t raw_now, int8_t sign);

/** Feed a new raw 16-bit counter value. Returns the signed delta. */
int16_t encoder_update(encoder_t *enc, uint16_t raw_now);

/** Counts in @p dt_s -> wheel rpm for @p counts_per_rev (x4 counts). */
float encoder_counts_to_rpm(int32_t counts, float counts_per_rev, float dt_s);

/** Counts -> wheel travel [m]. */
float encoder_counts_to_m(int32_t counts, float counts_per_rev, float wheel_diameter_m);

#endif /* ENCODER_H */
