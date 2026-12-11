/**
 * @file tcs34725.h
 * @brief TCS34725 RGBC colour sensor on I2C1 (address 0x29).
 */
#ifndef TCS34725_H
#define TCS34725_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint16_t c;
    uint16_t r;
    uint16_t g;
    uint16_t b;
} tcs_rgbc_t;

/** Check ID (0x44 TCS34721/5, 0x4D TCS34723/7), set ATIME/gain, power on. */
bool tcs_init(void);

/**
 * Gain (1, 4, 16 or 60; other values round to the nearest lower step) and
 * integration time in 2.4 ms steps (1..255). 0 selects the default.
 * Applied immediately if the sensor is present.
 */
bool tcs_configure(uint8_t gain_x, uint8_t integ_steps);

/**
 * Non-blocking poll. Returns false on bus error. @p fresh is set when a new
 * integration result (AVALID) was read into @p out.
 */
bool tcs_poll(tcs_rgbc_t *out, bool *fresh);

bool tcs_present(void);

/* Diagnostics (TCS_DUMP command). */
bool tcs_read_reg(uint8_t reg, uint8_t *value);           /**< single-byte read */
bool tcs_read_burst(uint8_t buf[9]);                      /**< STATUS..BDATAH, auto-inc */

#endif /* TCS34725_H */
