/**
 * @file bsp_iwdg.h
 * @brief Independent watchdog. After a reset the motor pins float, the opto
 *        LEDs are off and both DRV8871 inputs are pulled HIGH = brake.
 */
#ifndef BSP_IWDG_H
#define BSP_IWDG_H

#include <stdbool.h>
#include <stdint.h>

bool bsp_iwdg_init(uint32_t timeout_ms);
void bsp_iwdg_kick(void);

#endif /* BSP_IWDG_H */
