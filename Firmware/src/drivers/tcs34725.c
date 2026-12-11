/**
 * @file tcs34725.c
 */
#include "drivers/tcs34725.h"

#include "app/app_config.h"
#include "bsp/bsp_i2c.h"
#include "bsp/bsp_system.h"

#define TCS_CMD           0x80u
#define TCS_CMD_AUTOINC   0xA0u
#define TCS_REG_ENABLE    0x00u
#define TCS_REG_ATIME     0x01u
#define TCS_REG_CONTROL   0x0Fu
#define TCS_REG_ID        0x12u
#define TCS_REG_STATUS    0x13u
#define TCS_ENABLE_PON    0x01u
#define TCS_ENABLE_AEN    0x02u
#define TCS_STATUS_AVALID 0x01u
#define TCS_ID_34725      0x44u
#define TCS_ID_34727      0x4Du
#define TCS_PON_DELAY_MS  3u
#define TCS_BURST_LEN     9u /* STATUS + C,R,G,B (16-bit LE each) */
#define TCS_REG_CDATAL    0x14u
#define TCS_DATA_LEN      8u
#define TCS_ATIME_FULL    256u

static uint8_t s_atime = TCS_ATIME;
static uint8_t s_gain_code = TCS_GAIN;

static bool s_present;

static bool write_reg(uint8_t reg, uint8_t value)
{
    return bsp_i2c_write(TCS_I2C_ADDR, (uint8_t)(TCS_CMD | reg), &value, 1u);
}

bool tcs_init(void)
{
    uint8_t id = 0u;
    s_present = false;
    if (!bsp_i2c_read(TCS_I2C_ADDR, (uint8_t)(TCS_CMD | TCS_REG_ID), &id, 1u)) {
        return false;
    }
    if ((id != TCS_ID_34725) && (id != TCS_ID_34727)) {
        return false;
    }
    if (!write_reg(TCS_REG_ATIME, s_atime) || !write_reg(TCS_REG_CONTROL, s_gain_code) ||
        !write_reg(TCS_REG_ENABLE, TCS_ENABLE_PON)) {
        return false;
    }
    bsp_delay_ms(TCS_PON_DELAY_MS); /* power-on settling (datasheet: 2.4 ms) */
    if (!write_reg(TCS_REG_ENABLE, (uint8_t)(TCS_ENABLE_PON | TCS_ENABLE_AEN))) {
        return false;
    }
    s_present = true;
    return true;
}

bool tcs_configure(uint8_t gain_x, uint8_t integ_steps)
{
    uint8_t code = TCS_GAIN;
    if (gain_x != 0u) {
        code = (gain_x >= 60u) ? 0x03u : ((gain_x >= 16u) ? 0x02u : ((gain_x >= 4u) ? 0x01u : 0x00u));
    }
    s_gain_code = code;
    s_atime = (integ_steps == 0u) ? TCS_ATIME : (uint8_t)(TCS_ATIME_FULL - integ_steps);
    if (!s_present) {
        return true;
    }
    return write_reg(TCS_REG_ATIME, s_atime) && write_reg(TCS_REG_CONTROL, s_gain_code);
}

bool tcs_present(void)
{
    return s_present;
}

bool tcs_read_reg(uint8_t reg, uint8_t *value)
{
    return bsp_i2c_read(TCS_I2C_ADDR, (uint8_t)(TCS_CMD | reg), value, 1u);
}

bool tcs_read_burst(uint8_t buf[9])
{
    return bsp_i2c_read(TCS_I2C_ADDR, (uint8_t)(TCS_CMD_AUTOINC | TCS_REG_STATUS), buf,
                        TCS_BURST_LEN);
}

static uint16_t le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

bool tcs_poll(tcs_rgbc_t *out, bool *fresh)
{
    /* Register by register on purpose: on the robot (09/11) the 9-byte
     * auto-increment read through the STM32F1 I2C returned the last byte
     * duplicated (BDATAH = BDATAL), while single-byte reads were correct.
     * Reading a low byte latches its high byte (datasheet), so each channel
     * stays consistent. 9 reads ~ 3 ms at 100 kHz, every COLOR_POLL_PERIOD_MS. */
    uint8_t status = 0u;
    uint8_t d[TCS_DATA_LEN];
    *fresh = false;
    if (!s_present || !tcs_read_reg(TCS_REG_STATUS, &status)) {
        return false;
    }
    if ((status & TCS_STATUS_AVALID) == 0u) {
        return true;
    }
    for (uint8_t i = 0u; i < TCS_DATA_LEN; ++i) {
        if (!tcs_read_reg((uint8_t)(TCS_REG_CDATAL + i), &d[i])) {
            return false;
        }
    }
    out->c = le16(&d[0]);
    out->r = le16(&d[2]);
    out->g = le16(&d[4]);
    out->b = le16(&d[6]);
    *fresh = true;
    return true;
}
