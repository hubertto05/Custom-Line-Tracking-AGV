/**
 * @file bsp_uart.c
 * @brief USART3 (PB10 TX / PB11 RX). TX: ring buffer drained by DMA1 channel 2;
 *        RX: RXNE interrupt into a ring buffer. Register level on the hot path,
 *        HAL only for the baud-rate set-up.
 */
#include "bsp/bsp_uart.h"

#include <string.h>

#include "app/app_config.h"
#include "stm32f1xx_hal.h"

#define UART_RX_IRQ_PRIORITY 2u
#define UART_TX_IRQ_PRIORITY 3u

static UART_HandleTypeDef s_uart;

static char s_tx_buf[UART_TX_BUF_SIZE];
static volatile uint32_t s_tx_head;     /* written by thread mode */
static volatile uint32_t s_tx_tail;     /* advanced in DMA ISR */
static volatile uint32_t s_tx_inflight; /* bytes owned by the DMA */
static volatile uint32_t s_tx_dropped;

static volatile uint8_t s_rx_buf[UART_RX_BUF_SIZE];
static volatile uint32_t s_rx_head; /* written by ISR */
static volatile uint32_t s_rx_tail; /* read by thread mode */
static volatile uint32_t s_rx_overflows;

/* Must be called with interrupts masked or from the DMA ISR. */
static void tx_kick(void)
{
    if ((s_tx_inflight != 0u) || (s_tx_head == s_tx_tail)) {
        return;
    }
    const uint32_t tail = s_tx_tail;
    const uint32_t head = s_tx_head;
    const uint32_t len = (head > tail) ? (head - tail) : (UART_TX_BUF_SIZE - tail);
    s_tx_inflight = len;
    DMA1_Channel2->CCR &= ~DMA_CCR_EN;
    DMA1_Channel2->CMAR = (uint32_t)(uintptr_t)&s_tx_buf[tail];
    DMA1_Channel2->CNDTR = len;
    DMA1_Channel2->CCR |= DMA_CCR_EN;
}

bool bsp_uart_init(uint32_t baud)
{
    __HAL_RCC_USART3_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();
    __HAL_AFIO_REMAP_USART3_DISABLE(); /* PB10/PB11 */

    GPIO_InitTypeDef g = {0};
    g.Pin = GPIO_PIN_10;
    g.Mode = GPIO_MODE_AF_PP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &g);
    g.Pin = GPIO_PIN_11;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &g);

    s_uart.Instance = USART3;
    s_uart.Init.BaudRate = baud;
    s_uart.Init.WordLength = UART_WORDLENGTH_8B;
    s_uart.Init.StopBits = UART_STOPBITS_1;
    s_uart.Init.Parity = UART_PARITY_NONE;
    s_uart.Init.Mode = UART_MODE_TX_RX;
    s_uart.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    s_uart.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&s_uart) != HAL_OK) {
        return false;
    }

    /* TX DMA: memory -> USART3->DR, byte wide, memory increment, TC interrupt. */
    DMA1_Channel2->CCR = 0u;
    DMA1_Channel2->CPAR = (uint32_t)(uintptr_t)&USART3->DR;
    DMA1_Channel2->CCR = DMA_CCR_MINC | DMA_CCR_DIR | DMA_CCR_TCIE | DMA_CCR_TEIE;
    USART3->CR3 |= USART_CR3_DMAT;
    HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, UART_TX_IRQ_PRIORITY, 0u);
    HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);

    /* RX interrupt. */
    USART3->CR1 |= USART_CR1_RXNEIE;
    HAL_NVIC_SetPriority(USART3_IRQn, UART_RX_IRQ_PRIORITY, 0u);
    HAL_NVIC_EnableIRQ(USART3_IRQn);
    return true;
}

size_t bsp_uart_tx_free(void)
{
    const uint32_t used = (s_tx_head + UART_TX_BUF_SIZE - s_tx_tail) % UART_TX_BUF_SIZE;
    return (size_t)(UART_TX_BUF_SIZE - 1u - used);
}

size_t bsp_uart_write(const char *data, size_t len)
{
    if ((data == NULL) || (len == 0u)) {
        return 0u;
    }
    if (len > bsp_uart_tx_free()) {
        s_tx_dropped = s_tx_dropped + 1u;
        return 0u;
    }
    uint32_t head = s_tx_head;
    const size_t first = (len < (UART_TX_BUF_SIZE - head)) ? len : (UART_TX_BUF_SIZE - head);
    memcpy(&s_tx_buf[head], data, first);
    if (first < len) {
        memcpy(&s_tx_buf[0], &data[first], len - first);
    }
    head = (head + (uint32_t)len) % UART_TX_BUF_SIZE;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_tx_head = head;
    tx_kick();
    __set_PRIMASK(primask);
    return len;
}

int bsp_uart_getc(void)
{
    if (s_rx_tail == s_rx_head) {
        return -1;
    }
    const uint8_t c = s_rx_buf[s_rx_tail];
    s_rx_tail = (s_rx_tail + 1u) % UART_RX_BUF_SIZE;
    return (int)c;
}

uint32_t bsp_uart_tx_dropped(void)
{
    return s_tx_dropped;
}

uint32_t bsp_uart_rx_overflows(void)
{
    return s_rx_overflows;
}

void DMA1_Channel2_IRQHandler(void)
{
    const uint32_t isr = DMA1->ISR;
    if ((isr & (DMA_ISR_TCIF2 | DMA_ISR_TEIF2)) != 0u) {
        DMA1->IFCR = DMA_IFCR_CGIF2;
        DMA1_Channel2->CCR &= ~DMA_CCR_EN;
        s_tx_tail = (s_tx_tail + s_tx_inflight) % UART_TX_BUF_SIZE;
        s_tx_inflight = 0u;
        tx_kick();
    }
}

void USART3_IRQHandler(void)
{
    const uint32_t sr = USART3->SR;
    if ((sr & (USART_SR_RXNE | USART_SR_ORE)) != 0u) {
        const uint8_t c = (uint8_t)USART3->DR; /* SR then DR read also clears ORE */
        if ((sr & USART_SR_ORE) != 0u) {
            /* Lost hardware bytes are as unsafe as a full software ring.
             * command_poll observes this counter and brakes/discards RX. */
            s_rx_overflows = s_rx_overflows + 1u;
        }
        const uint32_t next = (s_rx_head + 1u) % UART_RX_BUF_SIZE;
        if (next == s_rx_tail) {
            s_rx_overflows = s_rx_overflows + 1u;
        } else {
            s_rx_buf[s_rx_head] = c;
            s_rx_head = next;
        }
    }
}
