/**
 * @file bsp_enc.h
 * @brief Hardware quadrature counters (x4), 5 V Hall encoders on FT pins.
 *   MOTOR1 (J3): SIGA PA8 / SIGB PA9 -> TIM1 CH1/CH2
 *   MOTOR2 (J4): SIGA PB6 / SIGB PB7 -> TIM4 CH1/CH2
 * Which one is the left wheel: bsp/bsp_board.h.
 */
#ifndef BSP_ENC_H
#define BSP_ENC_H

#include <stdbool.h>
#include <stdint.h>

#include "common/agv_types.h"

bool bsp_enc_init(void);

/** Raw 16-bit counter of the encoder on the given wheel. */
uint16_t bsp_enc_read(wheel_id_t wheel);

/* ---- Bring-up diagnostic (ENC_DIAG): what each encoder input really does ----
 * Indexed by connector, not by wheel: 0 = J3 (TIM1, PA8/PA9), 1 = J4 (TIM4, PB6/PB7).
 * Channel 0 = SIGA, 1 = SIGB. */
#define BSP_ENC_CONNECTORS 2u

typedef struct {
    uint32_t captures[2]; /**< ticks in which the timer captured a rising edge (after its filter) */
    uint32_t toggles[2];  /**< pin level changes seen between ticks (GPIO IDR, no filter) */
    uint8_t level[2];     /**< pin level at the last sample */
    uint16_t count;       /**< raw counter at the last sample */
} bsp_enc_diag_t;

/** Called once per control tick (10 ms) from the tick interrupt. */
void bsp_enc_diag_sample(void);
void bsp_enc_diag_reset(void);
void bsp_enc_diag_get(uint8_t connector, bsp_enc_diag_t *out);

#endif /* BSP_ENC_H */
