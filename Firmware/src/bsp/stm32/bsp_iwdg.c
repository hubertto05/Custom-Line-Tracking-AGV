/**
 * @file bsp_iwdg.c
 * @brief Independent watchdog on LSI (40 kHz typical, 30..60 kHz worst case).
 *        Not frozen in debug on purpose: a halted core must not leave the
 *        motors driving.
 */
#include "bsp/bsp_iwdg.h"

#include "stm32f1xx_hal.h"

#define IWDG_LSI_HZ    40000u
#define IWDG_PRESCALER 32u

static IWDG_HandleTypeDef s_iwdg;

bool bsp_iwdg_init(uint32_t timeout_ms)
{
    const uint32_t reload = (timeout_ms * (IWDG_LSI_HZ / IWDG_PRESCALER)) / 1000u;
    if ((reload < 2u) || (reload > 0x0FFFu)) {
        return false;
    }
    s_iwdg.Instance = IWDG;
    s_iwdg.Init.Prescaler = IWDG_PRESCALER_32;
    s_iwdg.Init.Reload = reload;
    return HAL_IWDG_Init(&s_iwdg) == HAL_OK;
}

void bsp_iwdg_kick(void)
{
    (void)HAL_IWDG_Refresh(&s_iwdg);
}
