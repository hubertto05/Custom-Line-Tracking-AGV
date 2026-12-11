/**
 * @file bsp_i2c.c
 * @brief Software I2C on PB8 (SCL) / PB9 (SDA), open-drain GPIO. The protocol
 *        is in drivers/i2c_bitbang.c (unit-tested on the host); this file only
 *        provides the pin operations and the DWT based bit timing.
 *
 *        The I2C1 peripheral is deliberately never clocked (errata: it would
 *        take PB5 = TIM3_CH2 away from the motor PWM).
 */
#include "bsp/bsp_i2c.h"

#include "app/app_config.h"
#include "drivers/i2c_bitbang.h"
#include "stm32f1xx_hal.h"

#define PIN_SCL       GPIO_PIN_8
#define PIN_SDA       GPIO_PIN_9
#define CYCLES_PER_US (SYSCLK_HZ / 1000000u)

static void wait_us(uint32_t us)
{
    const uint32_t start = DWT->CYCCNT;
    const uint32_t cycles = us * CYCLES_PER_US;
    while ((DWT->CYCCNT - start) < cycles) {
        /* busy wait */
    }
}

static void scl_release(void) { GPIOB->BSRR = PIN_SCL; }
static void scl_low(void) { GPIOB->BRR = PIN_SCL; }
static void sda_release(void) { GPIOB->BSRR = PIN_SDA; }
static void sda_low(void) { GPIOB->BRR = PIN_SDA; }
static bool scl_read(void) { return (GPIOB->IDR & PIN_SCL) != 0u; }
static bool sda_read(void) { return (GPIOB->IDR & PIN_SDA) != 0u; }
static void delay_half(void) { wait_us(I2C_SOFT_HALF_PERIOD_US); }

static bool scl_wait_high(void)
{
    GPIOB->BSRR = PIN_SCL;
    const uint32_t start = DWT->CYCCNT;
    while ((GPIOB->IDR & PIN_SCL) == 0u) {
        if ((DWT->CYCCNT - start) > (I2C_SOFT_STRETCH_US * CYCLES_PER_US)) {
            return false;
        }
    }
    return true;
}

static const i2c_bb_ops_t k_ops = {scl_release, scl_low,    sda_release, sda_low,
                                   scl_read,    sda_read,   delay_half,  scl_wait_high};

bool bsp_i2c_init(void)
{
    GPIOB->BSRR = PIN_SCL | PIN_SDA;
    GPIO_InitTypeDef g = {0};
    g.Pin = PIN_SCL | PIN_SDA;
    g.Mode = GPIO_MODE_OUTPUT_OD;
    g.Pull = GPIO_NOPULL; /* R4 / R5 4.7 k on the board */
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &g);
    i2c_bb_bind(&k_ops);
    return i2c_bb_bus_clear();
}

void bsp_i2c_recover(void)
{
    (void)i2c_bb_bus_clear();
}

bool bsp_i2c_probe(uint8_t addr7)
{
    return i2c_bb_probe(addr7);
}

bool bsp_i2c_write_raw(uint8_t addr7, const uint8_t *data, size_t len)
{
    return i2c_bb_write_raw(addr7, data, len);
}

bool bsp_i2c_write(uint8_t addr7, uint8_t reg, const uint8_t *data, size_t len)
{
    return i2c_bb_write_reg(addr7, reg, data, len);
}

bool bsp_i2c_read(uint8_t addr7, uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_bb_read_reg(addr7, reg, data, len);
}
