/**
 * @file bsp_gpio.c
 * @brief Pin housekeeping of board KietPCB: safe levels first, then buttons,
 *        LEDs and unused pins.
 */
#include "bsp/bsp_gpio.h"

#include "bsp/bsp_system.h"
#include "stm32f1xx_hal.h"

#define PIN_PWM_ALL   (GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_0 | GPIO_PIN_1) /* GPIOB */
#define PIN_BUZZER    GPIO_PIN_3  /* GPIOA */
#define PIN_BTN_START GPIO_PIN_13 /* GPIOC */
#define PIN_BTN_MODE  GPIO_PIN_3  /* GPIOB */
#define PIN_LED_HEART GPIO_PIN_12 /* GPIOB */
#define PIN_LED_FAULT GPIO_PIN_13 /* GPIOB */

void bsp_gpio_init(void)
{
    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();

    /* JTAG off, SWD kept: frees PB3 (MODE button), PB4 (PWM) and PA15. */
    __HAL_AFIO_REMAP_SWJ_NOJTAG();

    GPIO_InitTypeDef g = {0};
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;

    /* Motor inputs: brake level (IN1 = IN2 = HIGH, isolators do not invert)
     * as plain GPIO until TIM3 takes over in bsp_pwm_init(). */
    HAL_GPIO_WritePin(GPIOB, PIN_PWM_ALL, GPIO_PIN_SET);
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pin = PIN_PWM_ALL;
    HAL_GPIO_Init(GPIOB, &g);

    /* Buzzer silent: PA3 must never rest HIGH (DC through the coil). */
    HAL_GPIO_WritePin(GPIOA, PIN_BUZZER, GPIO_PIN_RESET);
    g.Pin = PIN_BUZZER;
    HAL_GPIO_Init(GPIOA, &g);

    /* LEDs off. */
    HAL_GPIO_WritePin(GPIOB, PIN_LED_HEART | PIN_LED_FAULT, GPIO_PIN_RESET);
    g.Pin = PIN_LED_HEART | PIN_LED_FAULT;
    HAL_GPIO_Init(GPIOB, &g);

    /* Buttons: external 10 k pull-ups and 100 nF. */
    g.Mode = GPIO_MODE_INPUT;
    g.Pin = PIN_BTN_START;
    HAL_GPIO_Init(GPIOC, &g);
    g.Pin = PIN_BTN_MODE;
    HAL_GPIO_Init(GPIOB, &g);

    /* Not connected [netlist]: analog = lowest noise and power. */
    g.Mode = GPIO_MODE_ANALOG;
    g.Pin = GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_15;
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = GPIO_PIN_2 | GPIO_PIN_14 | GPIO_PIN_15;
    HAL_GPIO_Init(GPIOB, &g);
    g.Pin = GPIO_PIN_14 | GPIO_PIN_15;
    HAL_GPIO_Init(GPIOC, &g);
}

bool bsp_button_pressed(bsp_button_t button)
{
    if (button == BSP_BTN_START) {
        return (GPIOC->IDR & PIN_BTN_START) == 0u;
    }
    return (GPIOB->IDR & PIN_BTN_MODE) == 0u;
}

void bsp_led_set(bsp_led_t led, bool on)
{
    const uint32_t pin = (led == BSP_LED_FAULT) ? PIN_LED_FAULT : PIN_LED_HEART;
    if (on) {
        GPIOB->BSRR = pin;
    } else {
        GPIOB->BRR = pin;
    }
}
