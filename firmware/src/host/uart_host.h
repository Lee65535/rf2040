// SPDX-License-Identifier: MIT
/* UART host transport (docs/m3-design.md §6.3, §1.4, §2.2; M3-S4). core1 only (thread context, no IRQ),
 * flash. The board's UART from rf_board (Pico UART0 TX GP12 / RX GP13, RP2040-Zero UART1 TX GP4 / RX GP9;
 * never hard-coded here; the Zero's GP3 shares the UART_RX net and stays the Hi-Z input rf_board_init made
 * it: this module never touches it).
 *
 * RX: a DMA channel paced by DREQ_UARTn_RX moves every received byte from UARTDR into a 2 KB ring
 *   (.bss, 2048-aligned, write-side address wrap ring_size 11) with TRANS_COUNT 0xFFFFFFFF; it chains to
 *   a reload channel (unpaced, one 32-bit copy of the constant 0xFFFFFFFF into the data channel's
 *   AL1_TRANS_COUNT_TRIG), so the ring never stops. No CPU is involved: the ring keeps filling while
 *   core1 is parked for a flash op (§4.1 rule 3; 2 KB = 22 ms at 921600, a PN532 host sends at most one
 *   frame + ACKs, <= 280 B, §2.2).
 *   Positions are absolute byte counts mod 2^32. The write position comes from TRANS_COUNT:
 *     bytes since the last poll = prev - cur when cur <= prev, else prev + (0xFFFFFFFF - cur) (the count
 *     ran out, the reload wrote 0xFFFFFFFF, then counted down to cur) [§15.11 D-S4.1: §6.3 / §1.4 say
 *     "0xFFFFFFFF - TRANS_COUNT"; one DMA lap is 0xFFFFFFFF bytes, not 2^32, so that formula slips by one
 *     byte per lap (12.9 h at 921600); the lap-corrected sum keeps write position mod 2048 == the
 *     channel's write pointer offset].
 *   rf_uart_host_read() copies the bytes between the read and the write position; a lag above 2048 B
 *   (the DMA overwrote unread bytes, also detected after the copy) is an overrun: the unread data are
 *   dropped (read position := write position), counted, and the read returns RF_UART_OVERRUN in *flags
 *   so the caller resets its frame parser.
 * RX errors: byte-wide DMA reads of UARTDR drop the error bits 8-11, so OE / BE / PE / FE are polled from
 *   UARTRIS (raw, sticky until written to UARTICR) on every rf_uart_host_poll() and counted.
 * TX: a 2-entry queue of 512 B buffers drained by a TX DMA channel (DREQ_UARTn_TX). rf_uart_host_write()
 *   appends a frame to the newest entry while that entry has not started and has room, else takes the
 *   free entry; false only when both are taken and the newest one cannot hold it, so an ACK (6 B) is never
 *   refused behind a 2.9 ms response (a response of <= 275 B and its ACK fit one entry) [§15.11 D-S4.2:
 *   the append is an addition to §6.3's "one frame per entry"]. The queue advances in
 *   rf_uart_host_poll() (DMA idle -> next entry), and at once in write() when the DMA is idle.
 * Baud: 921600 (IBRD 3 FBRD 16 from clk_peri 48 MHz) or 115200 (settings uart_baud 1, O-2); clk_peri is
 *   48 MHz from PLL_USB at both clock ratios (§2.2). rf_uart_host_set_baud() applies only when the TX
 *   side is idle (queue empty, DMA done, UART TX FIFO empty and not BUSY); else it refuses (returns 0) and
 *   the caller retries (SetSerialBaudRate is applied after the host's ACK of the answer, §6.2).
 * Init (review fixes, §15.11): uart_init resets the UART, so an enabled transmitter is first drained
 *   (uart_tx_wait_blocking: core0's last boot lines); the RX reload's source word is in SRAM, not flash.
 * Log entries (review fix, §15.11): rf_uart_host_write_log puts diagnostics in an entry of its own, which
 *   rf_uart_host_drop_log can abort mid-transfer when a PN532 host starts talking.
 * Wake-up: the HSU preamble (55 55 00 00 ...) and any garbage are bytes like others; the PN532 frame
 *   parser (pn532_frame.h) skips them. rf_uart_host_flush_rx() drops the UART RX FIFO, the ring contents
 *   and the error flags (after the host-detect pull changes, which can produce break garbage). */
#ifndef UART_HOST_H
#define UART_HOST_H

#include <stdbool.h>
#include <stdint.h>

#define RF_UART_RING_BYTES   2048u             /* RX ring (ring_size 11) */
#define RF_UART_RING_BITS    11u
#define RF_UART_TXQ_BYTES    512u              /* one TX queue entry */
#define RF_UART_TXQ_N        2u
#define RF_UART_BAUD_DEFAULT 921600u           /* FR-UART-1 (settings uart_baud 0) */
#define RF_UART_BAUD_SLOW    115200u           /* settings uart_baud 1 (O-2) */

#define RF_UART_OVERRUN      0x01u             /* rf_uart_host_read *flags: unread bytes were dropped */

typedef struct {
    uint32_t rx_bytes, tx_bytes;               /* bytes handed to the reader / queued for TX */
    uint32_t overruns;                         /* ring lag > 2048 B */
    uint32_t err_oe, err_be, err_pe, err_fe;   /* UARTRIS error events seen */
    uint32_t tx_refused;                       /* rf_uart_host_write returned false */
    uint32_t tx_frames;                        /* TX DMA transfers started */
    uint32_t reloads;                          /* RX count laps seen (reload channel ran) */
    uint32_t baud;                             /* baud rate in force (actual, from the divisors) */
    uint32_t tx_log_cut;                       /* diagnostics bytes not sent (rf_uart_host_drop_log) */
} rf_uart_host_stats_t;

/* rf_board UART + pins (UART function, RX pull-up), 8N1, FIFOs on, DMACR RX + TX; claims three DMA
 * channels (RX data, RX reload, TX) and starts the endless RX ring. False: no free DMA channel. */
bool     rf_uart_host_init(uint32_t baud);
/* Copy up to max bytes received since the last call; *flags (may be NULL) gets RF_UART_OVERRUN when
 * unread data were lost (since the last call). */
uint32_t rf_uart_host_read(uint8_t *dst, uint32_t max, uint8_t *flags);
uint32_t rf_uart_host_rx_pending(void);        /* bytes waiting in the ring (capped at the ring size) */
/* Can a host frame of n bytes be queued now? Conservative until the next DMA progress poll. */
bool     rf_uart_host_tx_room(uint32_t n);
/* Queue one frame (1..512 B) for TX; false when the queue cannot take it now. */
bool     rf_uart_host_write(const uint8_t *src, uint32_t n);
/* Queue diagnostics text (1..512 B) as an entry of its own (never appended to); such entries can be cut
 * by rf_uart_host_drop_log. [§15.11 review fix] */
bool     rf_uart_host_write_log(const uint8_t *src, uint32_t n);
/* Stop diagnostics text: abort the TX DMA of a log entry being sent (dma_channel_abort; the <= 32 B already
 * in the UART TX FIFO and the character in the shifter still go out) and drop a queued one. Returns the
 * bytes not sent. host_link calls it when a host's first UART bytes turn the §6.6 drain off, before the
 * ACK is queued. [§15.11 review fix] */
uint32_t rf_uart_host_drop_log(void);
bool     rf_uart_host_tx_empty(void);          /* nothing queued or being sent by the DMA */
bool     rf_uart_host_tx_idle(void);           /* tx_empty and the UART TX FIFO / shifter idle */
uint32_t rf_uart_host_set_baud(uint32_t baud); /* the actual baud set, 0 = refused (TX not idle) */
void     rf_uart_host_flush_rx(void);
/* Per core1 iteration: TX queue progress, the RX lap count, the UARTRIS error poll. Returns the number
 * of RX error events seen by this call (OE / BE / PE / FE: "UART RX activity" for §6.6). */
uint32_t rf_uart_host_poll(void);
uint32_t rf_uart_host_errors(void);            /* OE + BE + PE + FE events so far */
uint32_t rf_uart_host_overruns(void);
const rf_uart_host_stats_t *rf_uart_host_stats(void);

#endif /* UART_HOST_H */
