/**
 * @file bsp_enc.c
 * @brief TIM1 (MOTOR1, PA8/PA9) and TIM4 (MOTOR2, PB6/PB7) in encoder mode
 *        TI12 (x4 counting). No RC filter on the board: the timer input
 *        filter and the internal pull-ups are used.
 */
#include "bsp/bsp_enc.h"

#include "app/app_config.h"
#include "bsp/bsp_board.h"
#include "stm32f1xx_hal.h"

static TIM_HandleTypeDef s_tim_m1; /* TIM1 */
static TIM_HandleTypeDef s_tim_m2; /* TIM4 */

static bool encoder_timer_init(TIM_HandleTypeDef *h, TIM_TypeDef *instance)
{
    h->Instance = instance;
    h->Init.Prescaler = 0u;
    h->Init.CounterMode = TIM_COUNTERMODE_UP;
    h->Init.Period = 0xFFFFu;
    h->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    h->Init.RepetitionCounter = 0u;
    h->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    TIM_Encoder_InitTypeDef enc = {0};
    enc.EncoderMode = TIM_ENCODERMODE_TI12;
    enc.IC1Polarity = TIM_ICPOLARITY_RISING;
    enc.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    enc.IC1Prescaler = TIM_ICPSC_DIV1;
    enc.IC1Filter = ENCODER_INPUT_FILTER;
    enc.IC2Polarity = TIM_ICPOLARITY_RISING;
    enc.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    enc.IC2Prescaler = TIM_ICPSC_DIV1;
    enc.IC2Filter = ENCODER_INPUT_FILTER;
    if (HAL_TIM_Encoder_Init(h, &enc) != HAL_OK) {
        return false;
    }
    return HAL_TIM_Encoder_Start(h, TIM_CHANNEL_ALL) == HAL_OK;
}

bool bsp_enc_init(void)
{
    GPIO_InitTypeDef g = {0};
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP; /* open-collector Hall outputs need a pull-up */

    /* MOTOR1 encoder J3 -> PA8 (A) / PA9 (B) -> TIM1 CH1/CH2, no remap.
     * TIM1 is an advanced timer; inputs need no MOE. */
    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_AFIO_REMAP_TIM1_DISABLE();
    g.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    HAL_GPIO_Init(GPIOA, &g);

    /* MOTOR2 encoder J4 -> PB6 (A) / PB7 (B) -> TIM4 CH1/CH2, no remap. */
    __HAL_RCC_TIM4_CLK_ENABLE();
    __HAL_AFIO_REMAP_TIM4_DISABLE();
    g.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    HAL_GPIO_Init(GPIOB, &g);

    return encoder_timer_init(&s_tim_m1, TIM1) && encoder_timer_init(&s_tim_m2, TIM4);
}

/* ---- Bring-up diagnostic ---------------------------------------------------- */

static volatile bsp_enc_diag_t s_diag[BSP_ENC_CONNECTORS];

static void diag_one(volatile bsp_enc_diag_t *d, TIM_TypeDef *tim, uint32_t idr, uint32_t pin_a,
                     uint32_t pin_b)
{
    /* CCxIF is set by a capture on TIxFPx (rising edge, after the input filter).
     * Only this diagnostic reads it; writing 0 clears a flag, 1 leaves it. */
    const uint32_t sr = tim->SR;
    if ((sr & TIM_SR_CC1IF) != 0u) {
        d->captures[0]++;
    }
    if ((sr & TIM_SR_CC2IF) != 0u) {
        d->captures[1]++;
    }
    tim->SR = ~(TIM_SR_CC1IF | TIM_SR_CC2IF | TIM_SR_CC1OF | TIM_SR_CC2OF);

    const uint8_t la = ((idr & pin_a) != 0u) ? 1u : 0u;
    const uint8_t lb = ((idr & pin_b) != 0u) ? 1u : 0u;
    if (la != d->level[0]) {
        d->toggles[0]++;
    }
    if (lb != d->level[1]) {
        d->toggles[1]++;
    }
    d->level[0] = la;
    d->level[1] = lb;
    d->count = (uint16_t)tim->CNT;
}

void bsp_enc_diag_sample(void)
{
    diag_one(&s_diag[0], TIM1, GPIOA->IDR, GPIO_PIN_8, GPIO_PIN_9);
    diag_one(&s_diag[1], TIM4, GPIOB->IDR, GPIO_PIN_6, GPIO_PIN_7);
}

void bsp_enc_diag_reset(void)
{
    for (uint32_t i = 0u; i < BSP_ENC_CONNECTORS; ++i) {
        s_diag[i].captures[0] = 0u;
        s_diag[i].captures[1] = 0u;
        s_diag[i].toggles[0] = 0u;
        s_diag[i].toggles[1] = 0u;
    }
}

void bsp_enc_diag_get(uint8_t connector, bsp_enc_diag_t *out)
{
    const volatile bsp_enc_diag_t *d = &s_diag[(connector < BSP_ENC_CONNECTORS) ? connector : 0u];
    for (uint32_t i = 0u; i < 2u; ++i) {
        out->captures[i] = d->captures[i];
        out->toggles[i] = d->toggles[i];
        out->level[i] = d->level[i];
    }
    out->count = d->count;
}

uint16_t bsp_enc_read(wheel_id_t wheel)
{
#if BOARD_MOTOR1_IS_LEFT
    return (wheel == WHEEL_LEFT) ? (uint16_t)TIM1->CNT : (uint16_t)TIM4->CNT;
#else
    return (wheel == WHEEL_LEFT) ? (uint16_t)TIM4->CNT : (uint16_t)TIM1->CNT;
#endif
}
