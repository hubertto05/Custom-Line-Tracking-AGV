/**
 * @file bsp_system.c
 * @brief STM32F103 clock tree, cycle counter, reset cause, fatal stop.
 */
#include "bsp/bsp_system.h"

#include "app/app_config.h"
#include "stm32f1xx_hal.h"

/* Register images used by bsp_fatal() (no HAL: must work from any fault). */
#define FATAL_PWM_PINS      (GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_0 | GPIO_PIN_1) /* GPIOB */
#define FATAL_PB_CRL_MASK   0x00FF00FFu /* PB0, PB1, PB4, PB5 */
#define FATAL_PB_CRL_OUT    0x00220022u /* push-pull output, 2 MHz */
#define FATAL_PB13_CRH_MASK 0x00F00000u /* FAULT LED */
#define FATAL_PB13_CRH_OUT  0x00200000u
#define FATAL_PA3_CRL_MASK  0x0000F000u /* buzzer */
#define FATAL_PA3_CRL_OUT   0x00002000u

static bsp_reset_cause_t s_reset_cause = BSP_RESET_OTHER;

static void capture_reset_cause(void)
{
    const uint32_t csr = RCC->CSR;
    if ((csr & RCC_CSR_IWDGRSTF) != 0u) {
        s_reset_cause = BSP_RESET_WATCHDOG;
    } else if ((csr & RCC_CSR_SFTRSTF) != 0u) {
        s_reset_cause = BSP_RESET_SOFTWARE;
    } else if ((csr & RCC_CSR_PORRSTF) != 0u) {
        s_reset_cause = BSP_RESET_POWER_ON;
    } else if ((csr & RCC_CSR_PINRSTF) != 0u) {
        s_reset_cause = BSP_RESET_PIN;
    } else {
        s_reset_cause = BSP_RESET_OTHER;
    }
    RCC->CSR |= RCC_CSR_RMVF;
}

bool bsp_system_init(void)
{
    capture_reset_cause();
    if (HAL_Init() != HAL_OK) {
        return false;
    }
    /* DWT cycle counter: execution-time statistics and I2C bit timing. */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    return true;
}

bool bsp_clock_init(void)
{
    RCC_OscInitTypeDef osc = {0};
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE | RCC_OSCILLATORTYPE_LSI;
    osc.HSEState = RCC_HSE_ON;
    osc.LSIState = RCC_LSI_ON; /* watchdog clock */
    osc.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLMUL = RCC_PLL_MUL9; /* 8 MHz * 9 = 72 MHz */
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        return false; /* crystal Y1 not running: still on HSI 8 MHz */
    }

    RCC_ClkInitTypeDef clk = {0};
    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 |
                    RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;  /* 72 MHz */
    clk.APB1CLKDivider = RCC_HCLK_DIV2;   /* 36 MHz, timers x2 = 72 MHz */
    clk.APB2CLKDivider = RCC_HCLK_DIV1;   /* 72 MHz */
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK) {
        return false;
    }

    RCC_PeriphCLKInitTypeDef pclk = {0};
    pclk.PeriphClockSelection = RCC_PERIPHCLK_ADC;
    pclk.AdcClockSelection = RCC_ADCPCLK2_DIV6; /* 12 MHz (max 14 MHz) */
    if (HAL_RCCEx_PeriphCLKConfig(&pclk) != HAL_OK) {
        return false;
    }
    return HAL_RCC_GetSysClockFreq() == SYSCLK_HZ;
}

uint32_t bsp_sysclk_hz(void)
{
    return HAL_RCC_GetSysClockFreq();
}

uint32_t bsp_time_ms(void)
{
    return HAL_GetTick();
}

void bsp_delay_ms(uint32_t ms)
{
    HAL_Delay(ms);
}

uint32_t bsp_cycles(void)
{
    return DWT->CYCCNT;
}

uint32_t bsp_cycles_per_us(void)
{
    return SYSCLK_HZ / 1000000u;
}

bsp_reset_cause_t bsp_reset_cause(void)
{
    return s_reset_cause;
}

uint32_t bsp_irq_save(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

void bsp_irq_restore(uint32_t state)
{
    __set_PRIMASK(state);
}

void bsp_fatal(void)
{
    __disable_irq();
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN;
    /* Motor inputs back to GPIO at the brake level (IN1 = IN2 = HIGH). */
    GPIOB->BSRR = FATAL_PWM_PINS | GPIO_PIN_13; /* + FAULT LED on */
    GPIOB->CRL = (GPIOB->CRL & ~FATAL_PB_CRL_MASK) | FATAL_PB_CRL_OUT;
    GPIOB->CRH = (GPIOB->CRH & ~FATAL_PB13_CRH_MASK) | FATAL_PB13_CRH_OUT;
    /* Buzzer pin LOW as GPIO: no DC through the coil, whatever TIM2 does. */
    GPIOA->BRR = GPIO_PIN_3;
    GPIOA->CRL = (GPIOA->CRL & ~FATAL_PA3_CRL_MASK) | FATAL_PA3_CRL_OUT;
    for (;;) {
        /* Wait for the independent watchdog (if running) to reset the MCU. */
    }
}
