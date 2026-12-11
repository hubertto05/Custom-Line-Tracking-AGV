/**
 * @file i2c_bitbang.c
 */
#include "drivers/i2c_bitbang.h"

#define RECOVER_CLOCKS 9u
#define READ_BIT       1u
#define BITS_PER_BYTE  8u

static const i2c_bb_ops_t *s_io;

void i2c_bb_bind(const i2c_bb_ops_t *ops)
{
    s_io = ops;
}

static bool start_cond(void)
{
    s_io->sda_release();
    if (!s_io->scl_wait_high()) {
        return false;
    }
    s_io->delay_half();
    if (!s_io->sda_read()) {
        return false; /* another master or a stuck slave holds SDA */
    }
    s_io->sda_low();
    s_io->delay_half();
    s_io->scl_low();
    return true;
}

static void stop_cond(void)
{
    s_io->sda_low();
    s_io->delay_half();
    (void)s_io->scl_wait_high();
    s_io->delay_half();
    s_io->sda_release();
    s_io->delay_half();
}

/* Returns true if the slave acknowledged. */
static bool write_byte(uint8_t byte)
{
    for (uint32_t i = 0u; i < BITS_PER_BYTE; ++i) {
        if ((byte & 0x80u) != 0u) {
            s_io->sda_release();
        } else {
            s_io->sda_low();
        }
        byte = (uint8_t)(byte << 1);
        s_io->delay_half();
        if (!s_io->scl_wait_high()) {
            return false;
        }
        s_io->delay_half();
        s_io->scl_low();
    }
    s_io->sda_release(); /* ACK bit belongs to the slave */
    s_io->delay_half();
    if (!s_io->scl_wait_high()) {
        return false;
    }
    const bool ack = !s_io->sda_read();
    s_io->delay_half();
    s_io->scl_low();
    return ack;
}

static bool read_byte(bool ack, uint8_t *out)
{
    uint8_t v = 0u;
    s_io->sda_release();
    for (uint32_t i = 0u; i < BITS_PER_BYTE; ++i) {
        s_io->delay_half();
        if (!s_io->scl_wait_high()) {
            return false;
        }
        v = (uint8_t)((uint8_t)(v << 1) | (s_io->sda_read() ? 1u : 0u));
        s_io->delay_half();
        s_io->scl_low();
    }
    if (ack) {
        s_io->sda_low();
    } else {
        s_io->sda_release();
    }
    s_io->delay_half();
    if (!s_io->scl_wait_high()) {
        return false;
    }
    s_io->delay_half();
    s_io->scl_low();
    s_io->sda_release();
    *out = v;
    return true;
}

bool i2c_bb_bus_clear(void)
{
    s_io->sda_release();
    s_io->scl_release();
    s_io->delay_half();
    for (uint32_t i = 0u; (i < RECOVER_CLOCKS) && !s_io->sda_read(); ++i) {
        s_io->scl_low();
        s_io->delay_half();
        s_io->scl_release();
        s_io->delay_half();
    }
    stop_cond();
    return s_io->scl_read() && s_io->sda_read();
}

static bool begin(uint8_t addr7, uint32_t read_bit)
{
    return start_cond() && write_byte((uint8_t)((uint8_t)(addr7 << 1) | read_bit));
}

bool i2c_bb_probe(uint8_t addr7)
{
    const bool ok = begin(addr7, 0u);
    stop_cond();
    return ok;
}

bool i2c_bb_write_raw(uint8_t addr7, const uint8_t *data, size_t len)
{
    bool ok = begin(addr7, 0u);
    for (size_t i = 0u; ok && (i < len); ++i) {
        ok = write_byte(data[i]);
    }
    stop_cond();
    return ok;
}

bool i2c_bb_write_reg(uint8_t addr7, uint8_t reg, const uint8_t *data, size_t len)
{
    bool ok = begin(addr7, 0u) && write_byte(reg);
    for (size_t i = 0u; ok && (i < len); ++i) {
        ok = write_byte(data[i]);
    }
    stop_cond();
    return ok;
}

bool i2c_bb_read_reg(uint8_t addr7, uint8_t reg, uint8_t *data, size_t len)
{
    /* Write the register pointer, repeated START, read; NACK on the last byte. */
    bool ok = (len > 0u) && begin(addr7, 0u) && write_byte(reg) && begin(addr7, READ_BIT);
    for (size_t i = 0u; ok && (i < len); ++i) {
        ok = read_byte((i + 1u) < len, &data[i]);
    }
    stop_cond();
    return ok;
}
