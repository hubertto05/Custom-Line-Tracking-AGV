/**
 * @file bsp_uart.h
 * @brief USART3 PB10 TX / PB11 RX, 115200 8N1. TX through DMA from a ring
 *        buffer (never blocks: data that does not fit is dropped and counted),
 *        RX by interrupt into a ring buffer.
 */
#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

bool bsp_uart_init(uint32_t baud);

/** Queue bytes. Returns number of bytes queued (all or none). */
size_t bsp_uart_write(const char *data, size_t len);

/** Free space in the TX ring. */
size_t bsp_uart_tx_free(void);

/** Next received byte or -1. */
int bsp_uart_getc(void);

uint32_t bsp_uart_tx_dropped(void);
uint32_t bsp_uart_rx_overflows(void);

#endif /* BSP_UART_H */
