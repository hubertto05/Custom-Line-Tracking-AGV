/**
 * @file fmt.h
 * @brief Allocation-free text formatting / parsing (no printf, no float printf).
 *        Floats are printed as fixed point with a given number of decimals.
 */
#ifndef FMT_H
#define FMT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    char *buf;
    size_t cap;
    size_t len;
    bool overflow;
} fmt_t;

void fmt_init(fmt_t *f, char *buf, size_t cap);
void fmt_char(fmt_t *f, char c);
void fmt_str(fmt_t *f, const char *s);
void fmt_u32(fmt_t *f, uint32_t v);
void fmt_i32(fmt_t *f, int32_t v);
/** Fixed point: value printed with @p decimals (0..6) digits after the point. */
void fmt_fixed(fmt_t *f, float value, uint32_t decimals);
/** Scaled integer: round(value * scale), e.g. mm -> 0.01 mm with scale 100. */
void fmt_scaled(fmt_t *f, float value, float scale);
/** NUL-terminate and return the length (excluding NUL). */
size_t fmt_end(fmt_t *f);

/** Parse a decimal number "[-+]123.456". Returns false on syntax error. */
bool fmt_parse_float(const char *s, float *out);

#endif /* FMT_H */
