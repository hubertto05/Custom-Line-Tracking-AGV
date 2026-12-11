/**
 * @file bsp_system.h
 * @brief Core start-up, clock, time base and reset cause of board KietPCB.
 *        HAL-free interface: implemented by bsp/stm32 (target) or bsp/sim (host).
 *
 * Boot order (main.c): bsp_system_init() -> bsp_gpio_init() (safe pin levels)
 * -> bsp_clock_init(). If the 8 MHz crystal does not start, the MCU stays on
 * the internal 8 MHz oscillator and the application must not drive the motors.
 */
#ifndef BSP_SYSTEM_H
#define BSP_SYSTEM_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    BSP_RESET_POWER_ON = 0,
    BSP_RESET_WATCHDOG,
    BSP_RESET_SOFTWARE,
    BSP_RESET_PIN,
    BSP_RESET_OTHER
} bsp_reset_cause_t;

/** HAL init on the internal oscillator, reset cause, cycle counter. */
bool bsp_system_init(void);

/** GPIO clocks, JTAG off (SWD kept), motor pins at brake level, buzzer LOW,
 *  LEDs, buttons, unused pins analog. */
void bsp_gpio_init(void);

/** SYSCLK 72 MHz from HSE 8 MHz x 9. Returns false if HSE / PLL fail; the
 *  core then keeps running from HSI at 8 MHz. */
bool bsp_clock_init(void);

/** Current SYSCLK in Hz (72 MHz normally, 8 MHz after an HSE failure). */
uint32_t bsp_sysclk_hz(void);

uint32_t bsp_time_ms(void);

/** Blocking delay (start-up only, never in the control path). */
void bsp_delay_ms(uint32_t ms);

/** Free running CPU cycle counter (DWT), for loop timing statistics. */
uint32_t bsp_cycles(void);
uint32_t bsp_cycles_per_us(void);

bsp_reset_cause_t bsp_reset_cause(void);

/** Global interrupt mask helpers for short critical sections. */
uint32_t bsp_irq_save(void);
void bsp_irq_restore(uint32_t state);

/** Last-resort stop: motor pins to brake level, buzzer LOW, FAULT LED on,
 *  then spin (the watchdog, if started, resets the MCU). */
void bsp_fatal(void);

#endif /* BSP_SYSTEM_H */
