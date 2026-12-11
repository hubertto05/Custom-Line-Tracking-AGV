/**
 * @file color_classifier.c
 */
#include "app/color_classifier.h"

#include <math.h>
#include <string.h>

#include "app/app_config.h"

#define COLOR_FEATURES 4u
#define COLOR_MIN_COUNT 1.0f
#define COLOR_ALL_REFS ((uint8_t)((1u << COLOR_REF_COUNT) - 1u))

void color_cfg_default(color_cfg_t *cfg)
{
    cfg->radius = COLOR_RADIUS_DEFAULT;
    cfg->margin = COLOR_MARGIN_DEFAULT;
    cfg->bright_weight = COLOR_BRIGHT_WEIGHT;
    cfg->votes_required = COLOR_VOTES_REQUIRED;
}

void color_cal_default(color_cal_t *cal)
{
    memset(cal, 0, sizeof(*cal));
}

static float corrected(uint16_t v, uint16_t dark)
{
    const float x = (float)v - (float)dark;
    return (x < COLOR_MIN_COUNT) ? COLOR_MIN_COUNT : x;
}

static void features(const color_cal_t *cal, const color_cfg_t *cfg, const tcs_rgbc_t *s,
                     float f[COLOR_FEATURES])
{
    const tcs_rgbc_t *dk = &cal->ref[COLOR_REF_DARK];
    const float r = corrected(s->r, dk->r);
    const float g = corrected(s->g, dk->g);
    const float b = corrected(s->b, dk->b);
    const float c = corrected(s->c, dk->c);
    const float c_empty = corrected(cal->ref[COLOR_REF_EMPTY].c, dk->c);
    const float sum = r + g + b;
    f[0] = r / sum;
    f[1] = g / sum;
    f[2] = b / sum;
    f[3] = cfg->bright_weight * (c / (c + c_empty));
}

static float distance(const float a[COLOR_FEATURES], const float b[COLOR_FEATURES])
{
    float acc = 0.0f;
    for (uint32_t i = 0u; i < COLOR_FEATURES; ++i) {
        const float d = a[i] - b[i];
        acc += d * d;
    }
    return sqrtf(acc);
}

bool color_cal_valid(const color_cal_t *cal)
{
    if ((cal == NULL) || ((cal->valid_mask & COLOR_ALL_REFS) != COLOR_ALL_REFS)) {
        return false;
    }
    /* Reject missing/identical references even when the saved valid bits are
     * set. This is a degeneracy check, not proof of reliable classification. */
    color_cfg_t cfg;
    float fe[COLOR_FEATURES], fr[COLOR_FEATURES], fb[COLOR_FEATURES];
    color_cfg_default(&cfg);
    features(cal, &cfg, &cal->ref[COLOR_REF_EMPTY], fe);
    features(cal, &cfg, &cal->ref[COLOR_REF_RED], fr);
    features(cal, &cfg, &cal->ref[COLOR_REF_BLUE], fb);
    return distance(fe, fr) > 0.005f && distance(fe, fb) > 0.005f &&
           distance(fr, fb) > 0.005f;
}

color_result_t color_classify(const color_cal_t *cal, const color_cfg_t *cfg,
                              const tcs_rgbc_t *sample)
{
    color_result_t res;
    float fs[COLOR_FEATURES];
    float fe[COLOR_FEATURES];
    float fr[COLOR_FEATURES];
    float fb[COLOR_FEATURES];
    features(cal, cfg, sample, fs);
    features(cal, cfg, &cal->ref[COLOR_REF_EMPTY], fe);
    features(cal, cfg, &cal->ref[COLOR_REF_RED], fr);
    features(cal, cfg, &cal->ref[COLOR_REF_BLUE], fb);

    res.d_empty = distance(fs, fe);
    res.d_red = distance(fs, fr);
    res.d_blue = distance(fs, fb);
    res.present = res.d_empty > cfg->radius;
    res.color = CARGO_COLOR_NONE;
    if (res.present) {
        const bool red_best = res.d_red < res.d_blue;
        const float best = red_best ? res.d_red : res.d_blue;
        const float second = red_best ? res.d_blue : res.d_red;
        if ((best <= cfg->radius) && ((second - best) >= cfg->margin)) {
            res.color = red_best ? CARGO_COLOR_RED : CARGO_COLOR_BLUE;
        } else {
            res.color = CARGO_COLOR_UNKNOWN;
        }
    }
    return res;
}

void color_vote_reset(color_vote_t *v)
{
    v->candidate = CARGO_COLOR_NONE;
    v->count = 0u;
    v->locked = CARGO_COLOR_NONE;
}

cargo_color_t color_vote_feed(color_vote_t *v, const color_cfg_t *cfg, const color_result_t *r)
{
    if (v->locked != CARGO_COLOR_NONE) {
        return v->locked;
    }
    const bool usable = (r->color == CARGO_COLOR_RED) || (r->color == CARGO_COLOR_BLUE);
    if (!usable) {
        v->candidate = CARGO_COLOR_NONE;
        v->count = 0u;
        return CARGO_COLOR_NONE;
    }
    if (r->color == v->candidate) {
        if (v->count < UINT8_MAX) {
            v->count++;
        }
    } else {
        v->candidate = r->color;
        v->count = 1u;
    }
    if (v->count >= cfg->votes_required) {
        v->locked = v->candidate;
    }
    return v->locked;
}
