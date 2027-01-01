/* SPDX-License-Identifier: MIT
 * Host mock of "hardware/uart.h" for the fwtests that compile src/host/uart_host.c (M3-S4): a PL011
 * register block per instance with the pico-sdk member names, the bit values of the RP2040 datasheet
 * (UARTFR / UARTRIS / UARTICR / UARTDMACR), and the SDK calls uart_host.c makes. The behaviour (RX / TX
 * FIFOs, error flags, divisors) is the model in tests/host/mock_uart_dma.c. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "pico.h"

typedef struct {
    volatile uint32_t dr, rsr, _pad0[4], fr, _pad1, ilpr, ibrd, fbrd, lcr_h, cr, ifls, imsc, ris, mis, icr,
        dmacr;
} uart_hw_t;
typedef struct uart_inst uart_inst_t;

extern uart_hw_t mock_uart_hw[2];
#define uart0 ((uart_inst_t *)&mock_uart_hw[0])
#define uart1 ((uart_inst_t *)&mock_uart_hw[1])

#define UART_UARTFR_BUSY_BITS   0x00000008u
#define UART_UARTFR_RXFE_BITS   0x00000010u
#define UART_UARTFR_TXFF_BITS   0x00000020u
#define UART_UARTFR_RXFF_BITS   0x00000040u
#define UART_UARTFR_TXFE_BITS   0x00000080u
#define UART_UARTRIS_FERIS_BITS 0x00000080u
#define UART_UARTRIS_PERIS_BITS 0x00000100u
#define UART_UARTRIS_BERIS_BITS 0x00000200u
#define UART_UARTRIS_OERIS_BITS 0x00000400u
#define UART_UARTICR_FEIC_BITS  0x00000080u
#define UART_UARTICR_PEIC_BITS  0x00000100u
#define UART_UARTICR_BEIC_BITS  0x00000200u
#define UART_UARTICR_OEIC_BITS  0x00000400u
#define UART_UARTDMACR_RXDMAE_BITS 0x00000001u
#define UART_UARTDMACR_TXDMAE_BITS 0x00000002u
#define UART_UARTCR_UARTEN_BITS 0x00000001u
#define UART_UARTCR_TXE_BITS    0x00000100u
#define UART_UARTCR_RXE_BITS    0x00000200u

typedef enum { UART_PARITY_NONE, UART_PARITY_EVEN, UART_PARITY_ODD } uart_parity_t;

static inline uint uart_get_index(uart_inst_t *u) { return (uart_hw_t *)u == &mock_uart_hw[1] ? 1u : 0u; }
static inline uart_hw_t *uart_get_hw(uart_inst_t *u) { return (uart_hw_t *)u; }
/* DREQ_UART0_TX 20, UART0_RX 21, UART1_TX 22, UART1_RX 23 (RP2040 dreq.h) */
static inline uint uart_get_dreq_num(uart_inst_t *u, bool is_tx)
{
    return 20u + 2u * uart_get_index(u) + (is_tx ? 0u : 1u);
}

uint uart_init(uart_inst_t *u, uint baudrate);          /* model: reset, 8N1 + FEN, CR on, DMACR RX|TX */
uint uart_set_baudrate(uart_inst_t *u, uint baudrate);  /* model: SDK divisor rule at clk_peri 48 MHz */
bool uart_is_readable(uart_inst_t *u);
char uart_getc(uart_inst_t *u);
/* model: the SDK spins on UARTFR.BUSY; time passes, so the TX FIFO goes to the wire. On a disabled UART
 * the silicon would spin forever: the model counts mock_ud.tx_wait_hang and returns (§15.11 review fix) */
void uart_tx_wait_blocking(uart_inst_t *u);
