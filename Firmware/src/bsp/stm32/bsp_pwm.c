/**
 * @file bsp_pwm.c
 * @brief TIM3 CH1..CH4 PWM on PB4, PB5, PB0, PB1 (partial remap) with a
 *        glitch-free start sequence. JTAG must already be off (bsp_gpio_init).
 */
#include "bsp/bsp_pwm.h"

#include "stm32f1xx_hal.h"

/* Board KietPCB: clocking I2C1 takes PB5 (MOTOR1 IN2) away from TIM3_CH2
 * (STM32F103 errata "I2C1 with TIM3_CH2 remapped"). The HAL I2C module must
 * stay disabled in include/stm32f1xx_hal_conf.h; I2C is bit-banged. */
#if defined(HAL_I2C_MODULE_ENABLED)
#error "HAL_I2C_MODULE_ENABLED must not be set on KietPCB (PB5 / TIM3_CH2 errata)"
#endif

#define PWM_PINS (GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_0 | GPIO_PIN_1)

static TIM_HandleTypeDef s_tim3;
static uint16_t s_period_ticks;
static uint32_t s_ticks_per_us;

static const uint32_t k_channel[BSP_PWM_CHANNELS] = {TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3,
                                                     TIM_CHANNEL_4};
/* Index = bsp_pwm_ch_t: M1_IN1, M1_IN2, M2_IN1, M2_IN2. */
static const uint16_t k_pin[BSP_PWM_CHANNELS] = {GPIO_PIN_4, GPIO_PIN_5, GPIO_PIN_0, GPIO_PIN_1};

bool bsp_pwm_init(uint32_t freq_hz, const bool initial_high[BSP_PWM_CHANNELS])
{
    /* 1) Drive the pins as plain GPIO at the requested (safe) level first. */
    for (uint32_t i = 0u; i < BSP_PWM_CHANNELS; ++i) {
        HAL_GPIO_WritePin(GPIOB, k_pin[i], initial_high[i] ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
    GPIO_InitTypeDef g = {0};
    g.Pin = PWM_PINS;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &g);

    /* 2) Configure TIM3 with compare values reproducing the same levels. */
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_AFIO_REMAP_TIM3_PARTIAL(); /* CH1 PB4, CH2 PB5, CH3 PB0, CH4 PB1 */

    /* APB1 prescaler is 2, so the timer clock is 2 x PCLK1 (72 MHz). */
    const uint32_t timer_clk_hz = 2u * HAL_RCC_GetPCLK1Freq();
    const uint32_t period = timer_clk_hz / freq_hz;
    if ((period < 100u) || (period > 65535u)) {
        return false;
    }
    s_period_ticks = (uint16_t)period;
    s_ticks_per_us = timer_clk_hz / 1000000u;

    s_tim3.Instance = TIM3;
    s_tim3.Init.Prescaler = 0u;
    s_tim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    s_tim3.Init.Period = period - 1u;
    s_tim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    s_tim3.Init.RepetitionCounter = 0u;
    s_tim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&s_tim3) != HAL_OK) {
        return false;
    }

    TIM_OC_InitTypeDef oc = {0};
    oc.OCMode = TIM_OCMODE_PWM1;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    for (uint32_t i = 0u; i < BSP_PWM_CHANNELS; ++i) {
        /* PWM1: HIGH while CNT < CCR. CCR = period -> always HIGH, 0 -> always LOW. */
        oc.Pulse = initial_high[i] ? period : 0u;
        if (HAL_TIM_PWM_ConfigChannel(&s_tim3, &oc, k_channel[i]) != HAL_OK) {
            return false;
        }
    }
    for (uint32_t i = 0u; i < BSP_PWM_CHANNELS; ++i) {
        if (HAL_TIM_PWM_Start(&s_tim3, k_channel[i]) != HAL_OK) {
            return false;
        }
    }

    /* 3) Timer outputs already match the GPIO levels: hand the pins over. */
    g.Mode = GPIO_MODE_AF_PP;
    HAL_GPIO_Init(GPIOB, &g);
    return true;
}

uint16_t bsp_pwm_period(void)
{
    return s_period_ticks;
}

uint32_t bsp_pwm_ticks_per_us(void)
{
    return s_ticks_per_us;
}

void bsp_pwm_set(bsp_pwm_ch_t ch, uint16_t high_ticks)
{
    if ((uint32_t)ch >= BSP_PWM_CHANNELS) {
        return;
    }
    if (high_ticks > s_period_ticks) {
        high_ticks = s_period_ticks;
    }
    __HAL_TIM_SET_COMPARE(&s_tim3, k_channel[ch], high_ticks);
}
