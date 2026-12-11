/**
 * @file bsp_sim.h
 * @brief Host (native) implementation of the BSP for unit tests: every
 *        hardware input can be injected and every output inspected.
 */
#ifndef BSP_SIM_H
#define BSP_SIM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "bsp/bsp_adc.h"
#include "bsp/bsp_pwm.h"
#include "bsp/bsp_system.h"
#include "bsp/bsp_gpio.h"
#include "common/agv_types.h"
#include "drivers/tcs34725.h"

#define BSP_SIM_PWM_PERIOD 3600u /* 72 MHz / 20 kHz */

void bsp_sim_reset(void);

void bsp_sim_set_time_ms(uint32_t t_ms);
void bsp_sim_advance_ms(uint32_t dt_ms);

void bsp_sim_set_enc(wheel_id_t wheel, uint16_t raw);
void bsp_sim_set_adc(const uint16_t raw[BSP_ADC_LINE_CHANNELS]);
void bsp_sim_set_vbat(float volts);
void bsp_sim_set_vbat_raw(uint16_t pos,uint16_t neg);
void bsp_sim_set_button(bsp_button_t button,bool pressed);

uint16_t bsp_sim_pwm(bsp_pwm_ch_t ch);
bool bsp_sim_pwm_started(void);

void bsp_sim_set_tcs(bool present, const tcs_rgbc_t *sample);

const char *bsp_sim_uart_output(void);
void bsp_sim_uart_clear(void);
void bsp_sim_uart_inject(const char *text);

bool bsp_sim_watchdog_kicked(void);
void bsp_sim_set_reset_cause(bsp_reset_cause_t cause);

#endif /* BSP_SIM_H */
