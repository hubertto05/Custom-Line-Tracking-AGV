/**
 * @file battery.h
 * @brief 3S Li-ion battery monitor: ADC counts -> volts, one-point calibration,
 *        low-pass filter and a state with hold times and hysteresis.
 *
 *   V_bat = (V_PA7 - V_PA2) / 8 (HCPL-7840) * (100k + 1k5) / 1k5 * gain
 *
 * States:
 *   ABSENT  reading below VBAT_ABSENT_V: USB only, the driver side has no
 *           supply. Not a fault, but the motors must not be commanded.
 *   OK
 *   WARN    below warn_v: finish the run, do not start a new mission.
 *   CUTOFF  below cut_v at rest for VBAT_CUT_REST_MS, or below VBAT_CUT_RUN_V
 *           during a mission for VBAT_CUT_RUN_MS.
 */
#ifndef BATTERY_H
#define BATTERY_H

#include <stdbool.h>
#include <stdint.h>

typedef enum { BATT_ABSENT = 0, BATT_OK, BATT_WARN, BATT_CUTOFF } battery_state_t;

typedef struct {
    float gain;   /**< calibration factor (VBAT_CAL), 1.0 = nominal */
    float warn_v;
    float cut_v;
} battery_cfg_t;

typedef struct {
    battery_cfg_t cfg;
    float v_inst;       /**< last sample, calibrated */
    float v_filt;       /**< low-pass filtered */
    bool primed;
    battery_state_t state;
    uint32_t low_ms;
    uint32_t absent_ms;
} battery_t;

/** Nominal conversion times @p gain; negative differences give 0 V. */
float battery_counts_to_v(uint16_t pos_counts, uint16_t neg_counts, float gain);

void battery_init(battery_t *b, const battery_cfg_t *cfg);
/** Change thresholds / gain without restarting the filter. */
void battery_set_cfg(battery_t *b, const battery_cfg_t *cfg);

/** One sample every @p dt_ms. @p in_mission selects the under-load cut-off. */
battery_state_t battery_update(battery_t *b, uint16_t pos_counts, uint16_t neg_counts,
                               bool in_mission, uint32_t dt_ms);

static inline float battery_voltage(const battery_t *b)
{
    return b->v_filt;
}

static inline battery_state_t battery_state(const battery_t *b)
{
    return b->state;
}

/** Rough state of charge [0..100 %] of a 3S pack from its resting voltage. */
uint8_t battery_percent(float pack_v);

/** Text for STATUS / OLED. */
const char *battery_state_name(battery_state_t s);

#endif /* BATTERY_H */
