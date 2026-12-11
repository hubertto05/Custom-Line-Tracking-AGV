/**
 * @file bsp_tick.c
 * @brief Control loop heartbeat: every N-th SysTick (1 ms) interrupt.
 */
#include "bsp/bsp_tick.h"

#include "stm32f1xx_hal.h"

#define TICK_IRQ_PRIORITY 1u    /* above the UART interrupts (2, 3) */
#define SYSTICK_PERIOD_US 1000u
#define TICK_DIVIDER_MAX  255u

static bsp_tick_cb_t s_cb;
static uint8_t s_divider;
static volatile uint8_t s_count;
static volatile bool s_running;

bool bsp_tick_init(uint32_t period_us, bsp_tick_cb_t cb)
{
    const uint32_t div = period_us / SYSTICK_PERIOD_US;
    if ((cb == NULL) || (div == 0u) || (div > TICK_DIVIDER_MAX) ||
        ((period_us % SYSTICK_PERIOD_US) != 0u)) {
        return false;
    }
    s_cb = cb;
    s_divider = (uint8_t)div;
    s_count = 0u;
    HAL_NVIC_SetPriority(SysTick_IRQn, TICK_IRQ_PRIORITY, 0u);
    return true;
}

void bsp_tick_start(void)
{
    s_count = 0u;
    s_running = true;
}

void bsp_tick_systick_isr(void)
{
    if (!s_running) {
        return;
    }
    const uint8_t n = (uint8_t)(s_count + 1u);
    if (n >= s_divider) {
        s_count = 0u;
        s_cb();
    } else {
        s_count = n;
    }
}
