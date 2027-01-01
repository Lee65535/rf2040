// SPDX-License-Identifier: MIT
/* UART host transport (docs/m3-design.md §6.3; M3-S4). See uart_host.h. core1 thread only, flash.
 * Host builds compile this file against tests/host/mock/hardware/{uart,dma,gpio}.h (a register / DMA
 * model: fwtest_uart_host, fwtest_pn532_session). */
#include "uart_host.h"

#include <stddef.h>

#include "hardware/uart.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"

#include "rf_board.h"

/* RX data channel TRANS_COUNT per lap (the reload value). 0xFFFFFFFF on the target; a host test build sets a
 * small value (-DRF_UART_RX_COUNT=3000u, fwtest_uart_host) so the lap arithmetic is exercised. */
#ifndef RF_UART_RX_COUNT
#define RF_UART_RX_COUNT 0xFFFFFFFFu
#endif

/* On the app the linker puts this before .data to keep SRAM code growth
 * from displacing all of .bss by a whole DMA-ring alignment step. */
static uint8_t s_ring[RF_UART_RING_BYTES] __attribute__((aligned(RF_UART_RING_BYTES), section(".bss.rf_uart_rx")));
/* copied into AL1_TRANS_COUNT_TRIG by the reload channel at every lap end. NOT const (review fix): a const
 * object lands in flash, and a lap end during an S2 flash op (XIP off, §4.1) would make the reload DMA read
 * XIP; in .data (SRAM) nothing the RX DMA reads is in flash (fwtest_uart_host checks the source is writable
 * memory; the app ELF has it at 0x2000xxxx). */
static uint32_t s_reload_count = RF_UART_RX_COUNT;

typedef struct {
    uint8_t  buf[RF_UART_TXQ_BYTES];
    uint16_t n;
    uint8_t  log;               /* diagnostics text (rf_uart_host_write_log): never appended to, droppable */
} txq_t;

static struct {
    uart_inst_t *u;
    int      ch_rx, ch_reload, ch_tx;
    bool     up;
    uint32_t cnt_prev;          /* data channel TRANS_COUNT at the last update */
    uint32_t wr_abs, rd_abs;    /* absolute byte positions, mod 2^32 */
    bool     ovr_pending;       /* an overrun not yet reported through rf_uart_host_read */
    txq_t    q[RF_UART_TXQ_N];
    uint8_t  q_head, q_count;   /* FIFO order; q[q_head] is the oldest */
    bool     sending;           /* the TX DMA runs q[q_head] */
} U;

static rf_uart_host_stats_t S;

_Static_assert((RF_UART_RING_BYTES & (RF_UART_RING_BYTES - 1u)) == 0u &&
               (1u << RF_UART_RING_BITS) == RF_UART_RING_BYTES, "RX ring: power of 2, ring_size bits");
_Static_assert(RF_UART_TXQ_N == 2u, "TX queue: two entries (§6.3)");

/* ---------------------------------------------------------------- RX positions */
static void wr_update(void)
{
    const uint32_t cur = dma_channel_hw_addr((uint)U.ch_rx)->transfer_count;
    uint32_t d;
    if (cur <= U.cnt_prev) {
        d = U.cnt_prev - cur;
    } else {
        /* the count ran out (prev bytes), the reload wrote RF_UART_RX_COUNT, then it counted down to cur
         * (at most one lap between two updates: a lap is 12.9 h at 921600, the ring 22 ms) */
        d = U.cnt_prev + (RF_UART_RX_COUNT - cur);
        S.reloads++;
    }
    U.cnt_prev = cur;
    U.wr_abs += d;
}

static uint32_t lag(void) { return U.wr_abs - U.rd_abs; }

static void overrun(void)
{
    U.rd_abs = U.wr_abs;
    U.ovr_pending = true;
    S.overruns++;
}

uint32_t rf_uart_host_rx_pending(void)
{
    if (!U.up) return 0u;
    wr_update();
    const uint32_t l = lag();
    return l > RF_UART_RING_BYTES ? RF_UART_RING_BYTES : l;
}

uint32_t rf_uart_host_read(uint8_t *dst, uint32_t max, uint8_t *flags)
{
    uint8_t fl = 0u;
    uint32_t k = 0u;
    if (U.up) {
        wr_update();
        if (lag() > RF_UART_RING_BYTES) overrun();
        k = lag();
        if (k > max) k = max;
        const uint32_t start = U.rd_abs;
        for (uint32_t i = 0; i < k; i++) {
            dst[i] = s_ring[(start + i) & (RF_UART_RING_BYTES - 1u)];
        }
        wr_update();
        if (lag() > RF_UART_RING_BYTES) {   /* the DMA lapped the bytes just copied: not trustworthy */
            overrun();
            k = 0u;
        } else {
            U.rd_abs = start + k;
            S.rx_bytes += k;
        }
        if (U.ovr_pending) {
            U.ovr_pending = false;
            fl |= RF_UART_OVERRUN;
        }
    }
    if (flags != (uint8_t *)0) *flags = fl;
    return k;
}

void rf_uart_host_flush_rx(void)
{
    if (!U.up) return;
    uart_hw_t *hw = uart_get_hw(U.u);
    hw->dmacr &= ~UART_UARTDMACR_RXDMAE_BITS;           /* stop the RX DREQ while the FIFO is drained */
    while (uart_is_readable(U.u)) {
        (void)uart_getc(U.u);
    }
    hw->rsr = 0u;                                       /* UARTECR: clear the receive status */
    hw->icr = UART_UARTICR_OEIC_BITS | UART_UARTICR_BEIC_BITS | UART_UARTICR_PEIC_BITS | UART_UARTICR_FEIC_BITS;
    hw->dmacr |= UART_UARTDMACR_RXDMAE_BITS;
    wr_update();
    U.rd_abs = U.wr_abs;
    U.ovr_pending = false;
}

/* ---------------------------------------------------------------- TX queue */
static void tx_kick(void)
{
    if (U.sending || U.q_count == 0u) return;
    txq_t *e = &U.q[U.q_head];
    U.sending = true;
    S.tx_frames++;
    dma_channel_transfer_from_buffer_now((uint)U.ch_tx, e->buf, e->n);
}

static void pop_head(void)
{
    U.q[U.q_head].n = 0u;
    U.q[U.q_head].log = 0u;
    U.q_head = (uint8_t)((U.q_head + 1u) % RF_UART_TXQ_N);
    U.q_count--;
}

static void tx_progress(void)
{
    if (U.sending && !dma_channel_is_busy((uint)U.ch_tx)) {
        U.sending = false;
        pop_head();
    }
    tx_kick();
}

/* A host frame may share an unstarted entry with other host frames (D-S4.2). */
static txq_t *tx_appendable(uint32_t n)
{
    if (U.q_count == 0u || (U.sending && U.q_count == 1u)) return NULL;
    txq_t *e = &U.q[(U.q_head + U.q_count - 1u) % RF_UART_TXQ_N];
    return !e->log && e->n + n <= RF_UART_TXQ_BYTES ? e : NULL;
}

bool rf_uart_host_tx_room(uint32_t n)
{
    return U.up && n != 0u && n <= RF_UART_TXQ_BYTES &&
           (U.q_count < RF_UART_TXQ_N || tx_appendable(n) != NULL);
}

static bool tx_put(const uint8_t *src, uint32_t n, bool log)
{
    if (!U.up || n == 0u || n > RF_UART_TXQ_BYTES) {
        S.tx_refused++;
        return false;
    }
    tx_progress();
    txq_t *e = log ? NULL : tx_appendable(n);
    if (e == NULL) {
        if (U.q_count >= RF_UART_TXQ_N) {
            S.tx_refused++;
            return false;
        }
        e = &U.q[(U.q_head + U.q_count) % RF_UART_TXQ_N];
        e->n = 0u;
        e->log = log ? 1u : 0u;
        U.q_count++;
    }
    for (uint32_t i = 0; i < n; i++) {
        e->buf[e->n + i] = src[i];
    }
    e->n = (uint16_t)(e->n + n);
    S.tx_bytes += n;
    tx_kick();
    return true;
}

bool rf_uart_host_write(const uint8_t *src, uint32_t n) { return tx_put(src, n, false); }
bool rf_uart_host_write_log(const uint8_t *src, uint32_t n) { return tx_put(src, n, true); }

uint32_t rf_uart_host_drop_log(void)
{
    if (!U.up) return 0u;
    tx_progress();
    uint32_t cut = 0u;
    if (U.sending && U.q[U.q_head].log) {
        dma_channel_abort((uint)U.ch_tx);      /* TX channel chains to itself: no chain trigger (RP2040-E13) */
        cut += dma_channel_hw_addr((uint)U.ch_tx)->transfer_count;   /* not yet moved into the TX FIFO */
        U.sending = false;
        pop_head();
    }
    /* a log entry not started yet: only ever the newest (the head is always started, tx_kick) */
    if (U.q_count != 0u) {
        const uint8_t i = (uint8_t)((U.q_head + U.q_count - 1u) % RF_UART_TXQ_N);
        if (U.q[i].log && !(U.sending && i == U.q_head)) {
            cut += U.q[i].n;
            U.q[i].n = 0u;
            U.q[i].log = 0u;
            U.q_count--;
        }
    }
    S.tx_log_cut += cut;
    tx_kick();
    return cut;
}

bool rf_uart_host_tx_empty(void)
{
    if (!U.up) return true;
    tx_progress();
    return U.q_count == 0u && !U.sending;
}

bool rf_uart_host_tx_idle(void)
{
    if (!rf_uart_host_tx_empty()) return false;
    const uint32_t fr = uart_get_hw(U.u)->fr;
    return (fr & UART_UARTFR_TXFE_BITS) != 0u && (fr & UART_UARTFR_BUSY_BITS) == 0u;
}

uint32_t rf_uart_host_set_baud(uint32_t baud)
{
    if (!U.up || !rf_uart_host_tx_idle()) return 0u;
    S.baud = uart_set_baudrate(U.u, baud);
    return S.baud;
}

/* ---------------------------------------------------------------- poll / init */
uint32_t rf_uart_host_poll(void)
{
    if (!U.up) return 0u;
    tx_progress();
    wr_update();
    uart_hw_t *hw = uart_get_hw(U.u);
    const uint32_t ris = hw->ris;
    uint32_t ev = 0u;
    const uint32_t m = UART_UARTRIS_OERIS_BITS | UART_UARTRIS_BERIS_BITS | UART_UARTRIS_PERIS_BITS |
                       UART_UARTRIS_FERIS_BITS;
    if ((ris & m) != 0u) {
        if (ris & UART_UARTRIS_OERIS_BITS) { S.err_oe++; ev++; }
        if (ris & UART_UARTRIS_BERIS_BITS) { S.err_be++; ev++; }
        if (ris & UART_UARTRIS_PERIS_BITS) { S.err_pe++; ev++; }
        if (ris & UART_UARTRIS_FERIS_BITS) { S.err_fe++; ev++; }
        hw->icr = ris & m;                     /* the matching UARTICR bits share the UARTRIS positions */
        hw->rsr = 0u;
    }
    return ev;
}

uint32_t rf_uart_host_errors(void) { return S.err_oe + S.err_be + S.err_pe + S.err_fe; }
uint32_t rf_uart_host_overruns(void) { return S.overruns; }
const rf_uart_host_stats_t *rf_uart_host_stats(void) { return &S; }

bool rf_uart_host_init(uint32_t baud)
{
    if (U.up) return true;
    U.u = rf_board.uart_index ? uart1 : uart0;
    const int rx = dma_claim_unused_channel(false);
    const int rl = dma_claim_unused_channel(false);
    const int tx = dma_claim_unused_channel(false);
    if (rx < 0 || rl < 0 || tx < 0) {
        if (rx >= 0) dma_channel_unclaim((uint)rx);
        if (rl >= 0) dma_channel_unclaim((uint)rl);
        if (tx >= 0) dma_channel_unclaim((uint)tx);
        return false;
    }
    U.ch_rx = rx;
    U.ch_reload = rl;
    U.ch_tx = tx;

    /* review fix: uart_init resets the UART block, which drops its TX FIFO. core0's last boot lines (the
     * BEH-MET-1 verdict, D-S4.5) can still be in it when core1 gets here without the 10 ms strap wait
     * (transport 0xFF): let them out first (<= 32 B + the shifter: 2.9 ms at 115200). Only an enabled
     * transmitter drains (BUSY stays set while the UART is disabled with FIFO bytes). */
    uart_hw_t *const hw0 = uart_get_hw(U.u);
    if ((hw0->cr & (UART_UARTCR_UARTEN_BITS | UART_UARTCR_TXE_BITS)) ==
        (UART_UARTCR_UARTEN_BITS | UART_UARTCR_TXE_BITS)) {
        uart_tx_wait_blocking(U.u);
    }
    S.baud = uart_init(U.u, baud);             /* reset, divisors, 8N1, FIFOs on, UART enabled (SDK) */
    uart_hw_t *hw = uart_get_hw(U.u);
    hw->dmacr = UART_UARTDMACR_RXDMAE_BITS | UART_UARTDMACR_TXDMAE_BITS;   /* the SDK sets it too; explicit */
    gpio_set_function(rf_board.uart_tx, GPIO_FUNC_UART);
    gpio_set_function(rf_board.uart_rx, GPIO_FUNC_UART);
    gpio_pull_up(rf_board.uart_rx);            /* idle high without a host: no break garbage */

    /* RX reload: one unpaced word copy of 0xFFFFFFFF into the data channel's AL1_TRANS_COUNT_TRIG */
    dma_channel_config c = dma_channel_get_default_config((uint)rl);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
    channel_config_set_read_increment(&c, false);
    channel_config_set_write_increment(&c, false);
    channel_config_set_dreq(&c, DREQ_FORCE);
    channel_config_set_chain_to(&c, (uint)rl);   /* chain to itself = no chain */
    dma_channel_configure((uint)rl, &c, &dma_channel_hw_addr((uint)rx)->al1_transfer_count_trig,
                          &s_reload_count, 1u, false);

    /* RX data: UARTDR -> ring, write-side wrap 2^11, endless count, chained to the reload */
    c = dma_channel_get_default_config((uint)rx);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_8);
    channel_config_set_read_increment(&c, false);
    channel_config_set_write_increment(&c, true);
    channel_config_set_ring(&c, true, RF_UART_RING_BITS);
    channel_config_set_dreq(&c, uart_get_dreq_num(U.u, false));
    channel_config_set_chain_to(&c, (uint)rl);
    U.cnt_prev = RF_UART_RX_COUNT;
    U.wr_abs = U.rd_abs = 0u;
    dma_channel_configure((uint)rx, &c, s_ring, &hw->dr, RF_UART_RX_COUNT, true);

    /* TX: queue entry -> UARTDR, paced by the TX DREQ (started per entry) */
    c = dma_channel_get_default_config((uint)tx);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_8);
    channel_config_set_read_increment(&c, true);
    channel_config_set_write_increment(&c, false);
    channel_config_set_dreq(&c, uart_get_dreq_num(U.u, true));
    dma_channel_configure((uint)tx, &c, &hw->dr, U.q[0].buf, 0u, false);

    U.q_head = U.q_count = 0u;
    U.q[0].n = U.q[1].n = 0u;
    U.q[0].log = U.q[1].log = 0u;
    U.sending = false;
    U.ovr_pending = false;
    U.up = true;
    rf_uart_host_flush_rx();
    return true;
}
