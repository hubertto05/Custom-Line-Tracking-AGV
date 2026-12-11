/**
 * @file stm32f1xx_it.c
 * @brief Core exception handlers. Peripheral IRQs live next to their BSP module.
 */
#include "bsp/bsp_system.h"
#include "bsp/bsp_tick.h"
#include "stm32f1xx_hal.h"

void SysTick_Handler(void)
{
    HAL_IncTick();
    bsp_tick_systick_isr(); /* control loop heartbeat, every 10th tick */
}

void NMI_Handler(void)
{
    bsp_fatal();
}

void HardFault_Handler(void)
{
    bsp_fatal();
}

void MemManage_Handler(void)
{
    bsp_fatal();
}

void BusFault_Handler(void)
{
    bsp_fatal();
}

void UsageFault_Handler(void)
{
    bsp_fatal();
}
