/**
 * @file color_classifier.h
 * @brief Cargo presence + colour classification from TCS34725 samples.
 *
 * Two separate decisions (context section 5):
 *   presence: the sample is far from the "empty tray" reference;
 *   colour  : nearest of RED / BLUE references with a margin, then a vote of
 *             COLOR_VOTES_REQUIRED identical consecutive results locks it.
 * Feature vector (dark-corrected): [r/(r+g+b), g/(r+g+b), b/(r+g+b),
 *                                   w * c/(c + c_empty)].
 */
#ifndef COLOR_CLASSIFIER_H
#define COLOR_CLASSIFIER_H

#include <stdbool.h>
#include <stdint.h>

#include "common/agv_types.h"
#include "drivers/tcs34725.h"

typedef enum {
    COLOR_REF_DARK = 0,
    COLOR_REF_EMPTY = 1,
    COLOR_REF_RED = 2,
    COLOR_REF_BLUE = 3,
    COLOR_REF_COUNT = 4
} color_ref_t;

typedef struct {
    tcs_rgbc_t ref[COLOR_REF_COUNT];
    uint8_t valid_mask; /**< bit i set when ref[i] has been calibrated */
} color_cal_t;

typedef struct {
    float radius;  /**< max feature distance to accept a reference */
    float margin;  /**< required gap between best and second best */
    float bright_weight;
    uint8_t votes_required;
} color_cfg_t;

typedef struct {
    bool present;
    cargo_color_t color; /**< RED/BLUE, UNKNOWN if ambiguous, NONE if empty */
    float d_empty;
    float d_red;
    float d_blue;
} color_result_t;

typedef struct {
    cargo_color_t candidate;
    uint8_t count;
    cargo_color_t locked;
} color_vote_t;

void color_cfg_default(color_cfg_t *cfg);
void color_cal_default(color_cal_t *cal);
bool color_cal_valid(const color_cal_t *cal);

color_result_t color_classify(const color_cal_t *cal, const color_cfg_t *cfg,
                              const tcs_rgbc_t *sample);

void color_vote_reset(color_vote_t *v);
/** Feed one result. Returns the locked colour (NONE until locked). */
cargo_color_t color_vote_feed(color_vote_t *v, const color_cfg_t *cfg, const color_result_t *r);

#endif /* COLOR_CLASSIFIER_H */
