/**
 * @file fmt.c
 */
#include "common/fmt.h"

#define FMT_MAX_DECIMALS 6u
#define FMT_INT_DIGITS   11u

static const uint32_t k_pow10[FMT_MAX_DECIMALS + 1u] = {1u, 10u, 100u, 1000u, 10000u, 100000u,
                                                         1000000u};

void fmt_init(fmt_t *f, char *buf, size_t cap)
{
    f->buf = buf;
    f->cap = cap;
    f->len = 0u;
    f->overflow = false;
    if (cap > 0u) {
        buf[0] = '\0';
    }
}

void fmt_char(fmt_t *f, char c)
{
    if ((f->len + 1u) < f->cap) {
        f->buf[f->len++] = c;
    } else {
        f->overflow = true;
    }
}

void fmt_str(fmt_t *f, const char *s)
{
    while ((s != NULL) && (*s != '\0')) {
        fmt_char(f, *s++);
    }
}

void fmt_u32(fmt_t *f, uint32_t v)
{
    char tmp[FMT_INT_DIGITS];
    uint32_t n = 0u;
    do {
        tmp[n++] = (char)('0' + (v % 10u));
        v /= 10u;
    } while ((v != 0u) && (n < FMT_INT_DIGITS));
    while (n > 0u) {
        fmt_char(f, tmp[--n]);
    }
}

void fmt_i32(fmt_t *f, int32_t v)
{
    if (v < 0) {
        fmt_char(f, '-');
        fmt_u32(f, (uint32_t)(-(v + 1)) + 1u);
    } else {
        fmt_u32(f, (uint32_t)v);
    }
}

void fmt_scaled(fmt_t *f, float value, float scale)
{
    const float x = value * scale;
    const float limit = 2.0e9f;
    if (!(x == x)) { /* NaN */
        fmt_str(f, "nan");
        return;
    }
    const float clamped = (x > limit) ? limit : ((x < -limit) ? -limit : x);
    fmt_i32(f, (int32_t)((clamped < 0.0f) ? (clamped - 0.5f) : (clamped + 0.5f)));
}

void fmt_fixed(fmt_t *f, float value, uint32_t decimals)
{
    if (decimals > FMT_MAX_DECIMALS) {
        decimals = FMT_MAX_DECIMALS;
    }
    if (!(value == value)) {
        fmt_str(f, "nan");
        return;
    }
    if (value < 0.0f) {
        fmt_char(f, '-');
        value = -value;
    }
    const float scale = (float)k_pow10[decimals];
    const float limit = 4.0e9f / scale;
    if (value > limit) {
        value = limit;
    }
    /* Split before scaling so large integers keep their precision. */
    uint32_t ip = (uint32_t)value;
    uint32_t fp = (uint32_t)(((value - (float)ip) * scale) + 0.5f);
    if (fp >= k_pow10[decimals]) {
        ip += 1u;
        fp -= k_pow10[decimals];
    }
    fmt_u32(f, ip);
    if (decimals > 0u) {
        fmt_char(f, '.');
        for (uint32_t d = decimals; d > 0u; --d) {
            fmt_char(f, (char)('0' + ((fp / k_pow10[d - 1u]) % 10u)));
        }
    }
}

size_t fmt_end(fmt_t *f)
{
    if (f->cap > 0u) {
        f->buf[(f->len < f->cap) ? f->len : (f->cap - 1u)] = '\0';
    }
    return f->len;
}

bool fmt_parse_float(const char *s, float *out)
{
    if ((s == NULL) || (*s == '\0')) {
        return false;
    }
    float sign = 1.0f;
    if ((*s == '-') || (*s == '+')) {
        sign = (*s == '-') ? -1.0f : 1.0f;
        s++;
    }
    float value = 0.0f;
    bool digits = false;
    while ((*s >= '0') && (*s <= '9')) {
        value = (value * 10.0f) + (float)(*s - '0');
        digits = true;
        s++;
    }
    if (*s == '.') {
        s++;
        float scale = 0.1f;
        while ((*s >= '0') && (*s <= '9')) {
            value += scale * (float)(*s - '0');
            scale *= 0.1f;
            digits = true;
            s++;
        }
    }
    if (!digits || (*s != '\0')) {
        return false;
    }
    *out = sign * value;
    return true;
}
