/**
 * @file bsp_adc.h
 * @brief ADC1 scan of 7 channels with circular DMA and oversampling.
 *   rank 1..5 = LINE1..LINE5 = PA0 (IN0), PA1 (IN1), PA4 (IN4), PA5 (IN5), PA6 (IN6)
 *   rank 6    = VOLTAGE_SENS+ = PA7 (IN7)   } HCPL-7840 differential output,
 *   rank 7    = VOLTAGE_SENS- = PA2 (IN2)   } battery voltage
 */
#ifndef BSP_ADC_H
#define BSP_ADC_H

#include <stdbool.h>
#include <stdint.h>

#define BSP_ADC_LINE_CHANNELS 5u
#define BSP_ADC_CHANNELS      7u

bool bsp_adc_init(void);

/** Average of the DMA buffer (last LINE_ADC_OVERSAMPLE scans), 12-bit counts. */
void bsp_adc_read_line(uint16_t out[BSP_ADC_LINE_CHANNELS]);

/** Averaged raw counts of the two battery-sense pins (PA7, PA2). */
void bsp_adc_read_vbat_raw(uint16_t *pos_counts, uint16_t *neg_counts);

#endif /* BSP_ADC_H */
