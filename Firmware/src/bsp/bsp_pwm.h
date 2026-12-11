/**
 * @file bsp_pwm.h
 * @brief TIM3 4-channel PWM (partial remap) driving the two DRV8871 through
 *        the ADuM1200 isolators (not inverting).
 *
 * Channel map [netlist KietPCB]:
 *   CH1 PB4 = ISO1_IN1 (MOTOR1 IN1)   CH2 PB5 = ISO1_IN2 (MOTOR1 IN2)
 *   CH3 PB0 = ISO2_IN1 (MOTOR2 IN1)   CH4 PB1 = ISO2_IN2 (MOTOR2 IN2)
 * Compare value = number of timer ticks the GPIO is HIGH in each period
 * (PWM mode 1). 0 = always LOW, period() = always HIGH.
 *
 * I2C1 must never be clocked on this board: errata "I2C1 with TIM3_CH2
 * remapped" would take PB5 away from the timer.
 */
#ifndef BSP_PWM_H
#define BSP_PWM_H

#include <stdbool.h>
#include <stdint.h>

#include "bsp/bsp_board.h"

#define BSP_PWM_CHANNELS 4u

typedef enum {
    BSP_PWM_M1_IN1 = 0,
    BSP_PWM_M1_IN2 = 1,
    BSP_PWM_M2_IN1 = 2,
    BSP_PWM_M2_IN2 = 3,
#if BOARD_MOTOR1_IS_LEFT
    BSP_PWM_LEFT_IN1 = BSP_PWM_M1_IN1,
    BSP_PWM_LEFT_IN2 = BSP_PWM_M1_IN2,
    BSP_PWM_RIGHT_IN1 = BSP_PWM_M2_IN1,
    BSP_PWM_RIGHT_IN2 = BSP_PWM_M2_IN2
#else
    BSP_PWM_LEFT_IN1 = BSP_PWM_M2_IN1,
    BSP_PWM_LEFT_IN2 = BSP_PWM_M2_IN2,
    BSP_PWM_RIGHT_IN1 = BSP_PWM_M1_IN1,
    BSP_PWM_RIGHT_IN2 = BSP_PWM_M1_IN2
#endif
} bsp_pwm_ch_t;

/**
 * Safe start sequence: pins are first driven as GPIO with the level given by
 * @p initial_high (true = GPIO HIGH), the timer is started with matching
 * compare values, and only then the pins are handed to the timer.
 */
bool bsp_pwm_init(uint32_t freq_hz, const bool initial_high[BSP_PWM_CHANNELS]);

/** Ticks per PWM period (ARR + 1). */
uint16_t bsp_pwm_period(void);

/** Timer ticks per microsecond (for the minimum pulse width). */
uint32_t bsp_pwm_ticks_per_us(void);

void bsp_pwm_set(bsp_pwm_ch_t ch, uint16_t high_ticks);

#endif /* BSP_PWM_H */
