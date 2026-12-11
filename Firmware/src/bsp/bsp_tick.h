/**
 * @file bsp_tick.h
 * @brief Control-loop heartbeat (Ts = 10 ms) divided from the 1 ms SysTick.
 *        (TIM4, used on the old board, is an encoder timer on KietPCB.)
 */
#ifndef BSP_TICK_H
#define BSP_TICK_H

#include <stdbool.h>
#include <stdint.h>

typedef void (*bsp_tick_cb_t)(void);

/** Call @p cb from the SysTick ISR every @p period_us (a multiple of 1 ms).
 *  Keep the callback short. */
bool bsp_tick_init(uint32_t period_us, bsp_tick_cb_t cb);
void bsp_tick_start(void);

/** Called by SysTick_Handler every millisecond. */
void bsp_tick_systick_isr(void);

#endif /* BSP_TICK_H */
