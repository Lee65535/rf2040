// SPDX-License-Identifier: MIT
/* Test-side API of the UART / DMA model (tests/host/mock_uart_dma.c; M3-S4). */
#ifndef MOCK_UART_DMA_H
#define MOCK_UART_DMA_H

#include <stdbool.h>
#include <stdint.h>

#include "hardware/uart.h"
#include "hardware/dma.h"

typedef struct {
    uint8_t  wire[2][8192];          /* what each UART's TX shifter sent */
    uint32_t wire_n[2];
    uint32_t inits, baud_sets, baud_change_tx_busy, cpu_reads;
    uint32_t moved[NUM_DMA_CHANNELS], triggers[NUM_DMA_CHANNELS];
    uint32_t claim_limit;            /* 0: all 12; else at most this many channels claimable */
    uint32_t hw_addr_calls;
    void   (*on_hw_addr)(uint32_t call);   /* test hook: runs inside dma_channel_hw_addr (a DMA "during" code) */
    uint32_t aborts[NUM_DMA_CHANNELS];     /* dma_channel_abort calls */
    uint32_t tx_waits, tx_wait_hang;       /* uart_tx_wait_blocking calls; calls on a disabled UART */
    uintptr_t cfg_read[NUM_DMA_CHANNELS];  /* read address given to dma_channel_configure */
} mock_uart_dma_t;
extern mock_uart_dma_t mock_ud;

void     mock_uart_dma_reset(void);
bool     mock_uart_rx_push(unsigned uart, uint8_t b);   /* false: UART off or RX FIFO full (OE set) */
void     mock_uart_rx_error(unsigned uart, uint32_t ris_bits);
uint32_t mock_uart_rx_fifo(unsigned uart);
uint32_t mock_uart_tx_fifo(unsigned uart);
bool     mock_uart_tx_push(unsigned uart, uint8_t b);   /* a CPU write to UARTDR (core0's printf); false: FIFO full */
uint32_t mock_uart_tx_shift(unsigned uart, uint32_t n); /* TX FIFO -> wire, returns bytes sent */
uint32_t mock_dma_run(void);                            /* every channel until no DREQ allows a move */
uint32_t mock_dma_claimed(void);

#endif /* MOCK_UART_DMA_H */
