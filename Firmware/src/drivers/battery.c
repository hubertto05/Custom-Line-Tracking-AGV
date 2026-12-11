/**
 * @file battery.c
 */
#include "drivers/battery.h"

#include "app/app_config.h"

#define SOC_POINTS 11u

/* Resting open-circuit voltage per cell of a typical 2500 mAh 18650 (NMC),
 * 100 % ... 0 % in 10 % steps. 0 % is placed at 3.30 V/cell (the rest cut-off),
 * not at the 2.5 V datasheet limit, so the pack is never deep-discharged. */
static const float k_cell_v[SOC_POINTS] = {4.20f, 4.10f, 4.00f, 3.92f, 3.85f, 3.79f,
                                           3.73f, 3.68f, 3.60f, 3.50f, 3.30f};

float battery_counts_to_v(uint16_t pos_counts, uint16_t neg_counts, float gain)
{
    const float diff = (float)pos_counts - (float)neg_counts;
    if (diff <= 0.0f) {
        return 0.0f;
    }
    const float v_diff = (diff * ADC_VREF_V) / ADC_COUNTS_FULL_SCALE;
    return (v_diff / VBAT_ISO_GAIN) * VBAT_DIVIDER * gain;
}

void battery_init(battery_t *b, const battery_cfg_t *cfg)
{
    b->cfg = *cfg;
    b->v_inst = 0.0f;
    b->v_filt = 0.0f;
    b->primed = false;
    b->state = BATT_ABSENT;
    b->low_ms = 0u;
    b->absent_ms = 0u;
}

void battery_set_cfg(battery_t *b, const battery_cfg_t *cfg)
{
    b->cfg = *cfg;
}

battery_state_t battery_update(battery_t *b, uint16_t pos_counts, uint16_t neg_counts,
                               bool in_mission, uint32_t dt_ms)
{
    b->v_inst = battery_counts_to_v(pos_counts, neg_counts, b->cfg.gain);
    if (!b->primed) {
        b->v_filt = b->v_inst;
        b->primed = true;
    } else {
        const float dt_s = (float)dt_ms / 1000.0f;
        const float alpha = dt_s / (VBAT_FILTER_TAU_S + dt_s);
        b->v_filt += alpha * (b->v_inst - b->v_filt);
    }
    const float v = b->v_filt;

    if (v < VBAT_ABSENT_V) {
        b->low_ms = 0u;
        if (b->absent_ms < VBAT_ABSENT_MS) {
            b->absent_ms += dt_ms;
        }
        if ((b->absent_ms >= VBAT_ABSENT_MS) || (b->state == BATT_ABSENT)) {
            b->state = BATT_ABSENT;
        }
        return b->state;
    }
    b->absent_ms = 0u;

    const float cut_v = in_mission ? VBAT_CUT_RUN_V : b->cfg.cut_v;
    const uint32_t hold_ms = in_mission ? VBAT_CUT_RUN_MS : VBAT_CUT_REST_MS;
    if (v < cut_v) {
        if (b->low_ms < hold_ms) {
            b->low_ms += dt_ms;
        }
        if (b->low_ms >= hold_ms) {
            b->state = BATT_CUTOFF;
        }
    } else {
        b->low_ms = 0u;
    }

    if (b->state == BATT_CUTOFF) {
        if (v < (b->cfg.cut_v + VBAT_HYST_V)) {
            return b->state; /* latched until the voltage has clearly recovered */
        }
        b->state = BATT_WARN;
    }
    if (b->state == BATT_ABSENT) {
        b->state = (v < b->cfg.warn_v) ? BATT_WARN : BATT_OK;
    } else if (v < b->cfg.warn_v) {
        b->state = BATT_WARN;
    } else if (v >= (b->cfg.warn_v + VBAT_HYST_V)) {
        b->state = BATT_OK;
    } else {
        /* inside the hysteresis band: keep OK / WARN as it is */
    }
    return b->state;
}

uint8_t battery_percent(float pack_v)
{
    const float cell = pack_v / (float)VBAT_CELLS;
    if (cell >= k_cell_v[0]) {
        return 100u;
    }
    for (uint32_t i = 1u; i < SOC_POINTS; ++i) {
        if (cell >= k_cell_v[i]) {
            const float frac = (cell - k_cell_v[i]) / (k_cell_v[i - 1u] - k_cell_v[i]);
            const float soc = (10.0f * (float)(SOC_POINTS - 1u - i)) + (10.0f * frac);
            return (uint8_t)(soc + 0.5f);
        }
    }
    return 0u;
}

const char *battery_state_name(battery_state_t s)
{
    switch (s) {
    case BATT_OK:
        return "OK";
    case BATT_WARN:
        return "LOW";
    case BATT_CUTOFF:
        return "EMPTY";
    case BATT_ABSENT:
    default:
        return "NONE";
    }
}
