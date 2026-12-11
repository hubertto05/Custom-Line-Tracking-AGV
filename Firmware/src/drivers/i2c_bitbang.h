/**
 * @file i2c_bitbang.h
 * @brief HAL-free software I2C master (open-drain lines). The board layer
 *        supplies the pin operations; the protocol lives here so it can be
 *        unit-tested against a simulated slave on the host.
 */
#ifndef I2C_BITBANG_H
#define I2C_BITBANG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    void (*scl_release)(void); /**< let SCL float HIGH (pull-up) */
    void (*scl_low)(void);
    void (*sda_release)(void);
    void (*sda_low)(void);
    bool (*scl_read)(void);
    bool (*sda_read)(void);
    void (*delay_half)(void);  /**< half a bit period */
    /** Wait until SCL reads HIGH (clock stretching); false on timeout. */
    bool (*scl_wait_high)(void);
} i2c_bb_ops_t;

void i2c_bb_bind(const i2c_bb_ops_t *ops);

/** 9 clocks while SDA is held LOW by a slave, then STOP.
 *  Returns true if both lines are HIGH afterwards. */
bool i2c_bb_bus_clear(void);

bool i2c_bb_probe(uint8_t addr7);
bool i2c_bb_write_raw(uint8_t addr7, const uint8_t *data, size_t len);
bool i2c_bb_write_reg(uint8_t addr7, uint8_t reg, const uint8_t *data, size_t len);
bool i2c_bb_read_reg(uint8_t addr7, uint8_t reg, uint8_t *data, size_t len);

#endif /* I2C_BITBANG_H */
