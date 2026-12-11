/**
 * @file bsp_i2c.h
 * @brief Software (bit-banged) I2C master on PB8 (SCL) / PB9 (SDA), shared by
 *        the TCS34725 (J6) and the OLED (J7). Board pull-ups R4/R5 4.7 k.
 *
 * The hardware I2C1 peripheral must NOT be used on this board: clocking it
 * steals PB5 from TIM3_CH2 (STM32F103 errata), i.e. the PWM of MOTOR1.
 * Every call blocks for the length of the transfer (about 65 us per byte).
 */
#ifndef BSP_I2C_H
#define BSP_I2C_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** Returns false if SCL or SDA is stuck LOW after the bus-clear sequence. */
bool bsp_i2c_init(void);
bool bsp_i2c_write(uint8_t addr7, uint8_t reg, const uint8_t *data, size_t len);
bool bsp_i2c_read(uint8_t addr7, uint8_t reg, uint8_t *data, size_t len);

/** Write raw bytes after the address (devices without a register pointer). */
bool bsp_i2c_write_raw(uint8_t addr7, const uint8_t *data, size_t len);

/** True if a device acknowledges @p addr7. */
bool bsp_i2c_probe(uint8_t addr7);

/** Bus recovery (9 SCL clocks + STOP) after an error. */
void bsp_i2c_recover(void);

#endif /* BSP_I2C_H */
