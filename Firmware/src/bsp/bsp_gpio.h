/**
 * @file bsp_gpio.h
 * @brief Buttons and LEDs of board KietPCB.
 *   START  S1 -> PC13, MODE S2 -> PB3: 10 k pull-up + 100 nF, pressed = LOW
 *   HEARTBEAT D1 -> PB12, FAULT D2 -> PB13: HIGH = on
 */
#ifndef BSP_GPIO_H
#define BSP_GPIO_H

#include <stdbool.h>

typedef enum { BSP_BTN_START = 0, BSP_BTN_MODE = 1, BSP_BTN_COUNT = 2 } bsp_button_t;
typedef enum { BSP_LED_HEARTBEAT = 0, BSP_LED_FAULT = 1, BSP_LED_COUNT = 2 } bsp_led_t;

/** Raw (not debounced) state: true while the button is held down. */
bool bsp_button_pressed(bsp_button_t button);

void bsp_led_set(bsp_led_t led, bool on);

#endif /* BSP_GPIO_H */
