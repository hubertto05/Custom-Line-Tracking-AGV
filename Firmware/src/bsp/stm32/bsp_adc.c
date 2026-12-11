/**
 * @file bsp_adc.c
 * @brief ADC1 continuous scan of 7 channels, DMA1 channel 1 circular buffer.
 *        One scan = 7 x (239.5 + 12.5) cycles @ 12 MHz = 147 us, so the
 *        LINE_ADC_OVERSAMPLE-scan buffer spans ~4.7 ms of the 10 ms period.
 */
#include "bsp/bsp_adc.h"

#include "app/app_config.h"
#include "stm32f1xx_hal.h"

#define VBAT_POS_RANK 5u
#define VBAT_NEG_RANK 6u

static ADC_HandleTypeDef s_adc;
static DMA_HandleTypeDef s_dma;
static volatile uint16_t s_buf[LINE_ADC_OVERSAMPLE * BSP_ADC_CHANNELS];

/* Rank order [netlist KietPCB]. */
static const uint32_t k_channels[BSP_ADC_CHANNELS] = {
    ADC_CHANNEL_0, /* LINE1 PA0 */
    ADC_CHANNEL_1, /* LINE2 PA1 */
    ADC_CHANNEL_4, /* LINE3 PA4 */
    ADC_CHANNEL_5, /* LINE4 PA5 */
    ADC_CHANNEL_6, /* LINE5 PA6 */
    ADC_CHANNEL_7, /* VOLTAGE_SENS+ PA7 */
    ADC_CHANNEL_2  /* VOLTAGE_SENS- PA2 */
};

bool bsp_adc_init(void)
{
    GPIO_InitTypeDef g = {0};
    g.Mode = GPIO_MODE_ANALOG;
    g.Pull = GPIO_NOPULL;
    g.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 |
            GPIO_PIN_7;
    HAL_GPIO_Init(GPIOA, &g);

    __HAL_RCC_ADC1_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    s_dma.Instance = DMA1_Channel1;
    s_dma.Init.Direction = DMA_PERIPH_TO_MEMORY;
    s_dma.Init.PeriphInc = DMA_PINC_DISABLE;
    s_dma.Init.MemInc = DMA_MINC_ENABLE;
    s_dma.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    s_dma.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    s_dma.Init.Mode = DMA_CIRCULAR;
    s_dma.Init.Priority = DMA_PRIORITY_HIGH;
    if (HAL_DMA_Init(&s_dma) != HAL_OK) {
        return false;
    }
    __HAL_LINKDMA(&s_adc, DMA_Handle, s_dma);

    s_adc.Instance = ADC1;
    s_adc.Init.ScanConvMode = ADC_SCAN_ENABLE;
    s_adc.Init.ContinuousConvMode = ENABLE;
    s_adc.Init.DiscontinuousConvMode = DISABLE;
    s_adc.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    s_adc.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    s_adc.Init.NbrOfConversion = (uint32_t)BSP_ADC_CHANNELS;
    if (HAL_ADC_Init(&s_adc) != HAL_OK) {
        return false;
    }

    ADC_ChannelConfTypeDef ch = {0};
    ch.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
    for (uint32_t i = 0u; i < BSP_ADC_CHANNELS; ++i) {
        ch.Channel = k_channels[i];
        ch.Rank = ADC_REGULAR_RANK_1 + i;
        if (HAL_ADC_ConfigChannel(&s_adc, &ch) != HAL_OK) {
            return false;
        }
    }

    if (HAL_ADCEx_Calibration_Start(&s_adc) != HAL_OK) {
        return false;
    }
    /* DMA interrupts are not enabled in the NVIC: the buffer is simply polled. */
    return HAL_ADC_Start_DMA(&s_adc, (uint32_t *)(uintptr_t)s_buf,
                             LINE_ADC_OVERSAMPLE * BSP_ADC_CHANNELS) == HAL_OK;
}

static uint16_t average_rank(uint32_t rank)
{
    uint32_t sum = 0u;
    for (uint32_t s = 0u; s < LINE_ADC_OVERSAMPLE; ++s) {
        sum += s_buf[(s * BSP_ADC_CHANNELS) + rank];
    }
    return (uint16_t)((sum + (LINE_ADC_OVERSAMPLE / 2u)) / LINE_ADC_OVERSAMPLE);
}

void bsp_adc_read_line(uint16_t out[BSP_ADC_LINE_CHANNELS])
{
    for (uint32_t c = 0u; c < BSP_ADC_LINE_CHANNELS; ++c) {
        out[c] = average_rank(c);
    }
}

void bsp_adc_read_vbat_raw(uint16_t *pos_counts, uint16_t *neg_counts)
{
    *pos_counts = average_rank(VBAT_POS_RANK);
    *neg_counts = average_rank(VBAT_NEG_RANK);
}
