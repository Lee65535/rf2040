// SPDX-License-Identifier: MIT
/* Host model behind tests/host/mock/hardware/{uart,dma}.h (M3-S4; fwtest_uart_host, fwtest_pn532_session):
 *  - UART (PL011, RP2040 datasheet §4.2): 32-entry RX and TX FIFOs; a byte arriving with the RX FIFO full
 *    sets UARTRIS.OE and is lost; UARTFR mirrors RXFE / RXFF / TXFE / TXFF / BUSY; a write to UARTICR
 *    clears the matching UARTRIS bits (applied at the next model call, as the registers are plain memory);
 *    divisors by the SDK rule at clk_peri = 48 MHz; the "wire" collects what the TX shifter sent.
 *  - DMA (§2.5): per channel READ/WRITE address, TRANS_COUNT (counts down, readable), CTRL (EN, DATA_SIZE,
 *    INCR_*, RING_SIZE / RING_SEL address wrap, CHAIN_TO, TREQ_SEL, BUSY). A triggered channel moves data
 *    when its DREQ allows (UARTn RX: RX FIFO not empty and DMACR.RXDMAE; UARTn TX: TX FIFO not full and
 *    DMACR.TXDMAE; FORCE: always); at TRANS_COUNT 0 it stops and triggers CHAIN_TO unless that is itself;
 *    a write landing on a channel's AL1_TRANS_COUNT_TRIG sets its count and triggers it (the reload).
 *    TRANS_COUNT as the datasheet has it: a write sets the RELOAD value, each trigger copies it into the
 *    live counter, a read returns the live counter (so a chained one-word channel repeats per trigger).
 * Nothing moves unless the test calls mock_dma_run (time passes) or mock_uart_* (the host sends). */
#include "mock_uart_dma.h"

#include <string.h>

uart_hw_t mock_uart_hw[2];
static dma_channel_hw_t s_ch[NUM_DMA_CHANNELS];

static struct {
    uint8_t  rx[32]; uint32_t rx_n, rx_head;
    uint8_t  tx[32]; uint32_t tx_n, tx_head;
} M[2];

mock_uart_dma_t mock_ud;

/* ---------------------------------------------------------------- UART */
static void uart_sync(unsigned i)
{
    uart_hw_t *h = &mock_uart_hw[i];
    if (h->icr != 0u) {
        h->ris &= ~h->icr;
        h->icr = 0u;
    }
    uint32_t fr = 0u;
    if (M[i].rx_n == 0u) fr |= UART_UARTFR_RXFE_BITS;
    if (M[i].rx_n == 32u) fr |= UART_UARTFR_RXFF_BITS;
    if (M[i].tx_n == 0u) fr |= UART_UARTFR_TXFE_BITS;
    if (M[i].tx_n == 32u) fr |= UART_UARTFR_TXFF_BITS;
    if (M[i].tx_n != 0u) fr |= UART_UARTFR_BUSY_BITS;
    h->fr = fr;
}

static unsigned uart_idx(uart_inst_t *u) { return uart_get_index(u); }

static bool uart_on(unsigned i)
{
    const uint32_t m = UART_UARTCR_UARTEN_BITS | UART_UARTCR_RXE_BITS;
    return (mock_uart_hw[i].cr & m) == m;
}

static uint8_t rx_pop(unsigned i)
{
    uint8_t b = M[i].rx[M[i].rx_head];
    M[i].rx_head = (M[i].rx_head + 1u) % 32u;
    M[i].rx_n--;
    return b;
}

uint uart_set_baudrate(uart_inst_t *u, uint baud)
{
    const unsigned i = uart_idx(u);
    uart_sync(i);
    if (M[i].tx_n != 0u) mock_ud.baud_change_tx_busy++;   /* the SDK disables the UART around this */
    const uint32_t clk = 48000000u;
    const uint32_t div = (8u * clk / baud) + 1u;
    uint32_t ibrd = div >> 7, fbrd;
    if (ibrd == 0u) { ibrd = 1u; fbrd = 0u; }
    else if (ibrd >= 65535u) { ibrd = 65535u; fbrd = 0u; }
    else { fbrd = (div & 0x7fu) >> 1; }
    mock_uart_hw[i].ibrd = ibrd;
    mock_uart_hw[i].fbrd = fbrd;
    mock_ud.baud_sets++;
    return (4u * clk) / (64u * ibrd + fbrd);
}

uint uart_init(uart_inst_t *u, uint baud)
{
    const unsigned i = uart_idx(u);
    memset((void *)&mock_uart_hw[i], 0, sizeof mock_uart_hw[i]);
    memset(&M[i], 0, sizeof M[i]);
    const uint b = uart_set_baudrate(u, baud);
    mock_uart_hw[i].lcr_h = 0x70u;   /* WLEN 8, FEN */
    mock_uart_hw[i].cr = UART_UARTCR_UARTEN_BITS | UART_UARTCR_TXE_BITS | UART_UARTCR_RXE_BITS;
    mock_uart_hw[i].dmacr = UART_UARTDMACR_RXDMAE_BITS | UART_UARTDMACR_TXDMAE_BITS;
    mock_ud.inits++;
    uart_sync(i);
    return b;
}

bool uart_is_readable(uart_inst_t *u)
{
    const unsigned i = uart_idx(u);
    uart_sync(i);
    return M[i].rx_n != 0u;
}

char uart_getc(uart_inst_t *u)
{
    const unsigned i = uart_idx(u);
    uint8_t b = 0u;
    if (M[i].rx_n != 0u) b = rx_pop(i);
    mock_ud.cpu_reads++;
    uart_sync(i);
    return (char)b;
}

bool mock_uart_rx_push(unsigned i, uint8_t b)
{
    uart_sync(i);
    if (!uart_on(i)) return false;
    if (M[i].rx_n == 32u) {
        mock_uart_hw[i].ris |= UART_UARTRIS_OERIS_BITS;
        uart_sync(i);
        return false;
    }
    M[i].rx[(M[i].rx_head + M[i].rx_n) % 32u] = b;
    M[i].rx_n++;
    uart_sync(i);
    return true;
}

void mock_uart_rx_error(unsigned i, uint32_t ris_bits)
{
    uart_sync(i);
    mock_uart_hw[i].ris |= ris_bits;
}

uint32_t mock_uart_rx_fifo(unsigned i) { return M[i].rx_n; }

bool mock_uart_tx_push(unsigned i, uint8_t b)
{
    uart_sync(i);
    if (M[i].tx_n == 32u) return false;
    M[i].tx[(M[i].tx_head + M[i].tx_n) % 32u] = b;
    M[i].tx_n++;
    uart_sync(i);
    return true;
}

void uart_tx_wait_blocking(uart_inst_t *u)
{
    const unsigned i = uart_idx(u);
    mock_ud.tx_waits++;
    const uint32_t m = UART_UARTCR_UARTEN_BITS | UART_UARTCR_TXE_BITS;
    if ((mock_uart_hw[i].cr & m) != m) {
        if (M[i].tx_n != 0u) mock_ud.tx_wait_hang++;
        return;
    }
    (void)mock_uart_tx_shift(i, 32u);
}
uint32_t mock_uart_tx_fifo(unsigned i) { return M[i].tx_n; }

uint32_t mock_uart_tx_shift(unsigned i, uint32_t n)
{
    uint32_t k = 0u;
    while (k < n && M[i].tx_n != 0u) {
        const uint8_t b = M[i].tx[M[i].tx_head];
        M[i].tx_head = (M[i].tx_head + 1u) % 32u;
        M[i].tx_n--;
        if (mock_ud.wire_n[i] < sizeof mock_ud.wire[i]) mock_ud.wire[i][mock_ud.wire_n[i]] = b;
        mock_ud.wire_n[i]++;
        k++;
    }
    uart_sync(i);
    return k;
}

/* ---------------------------------------------------------------- DMA */
static uint32_t claimed;
static uint32_t s_reload[NUM_DMA_CHANNELS];   /* TRANS_COUNT as written: copied to the live counter per trigger */

dma_channel_hw_t *dma_channel_hw_addr(uint ch)
{
    for (unsigned i = 0; i < 2u; i++) uart_sync(i);
    mock_ud.hw_addr_calls++;
    if (mock_ud.on_hw_addr != 0) mock_ud.on_hw_addr(mock_ud.hw_addr_calls);
    return &s_ch[ch];
}

int dma_claim_unused_channel(bool required)
{
    (void)required;
    for (unsigned c = 0; c < NUM_DMA_CHANNELS; c++) {
        if (!(claimed & (1u << c))) {
            if (mock_ud.claim_limit != 0u && (unsigned)__builtin_popcount(claimed) >= mock_ud.claim_limit) return -1;
            claimed |= 1u << c;
            return (int)c;
        }
    }
    return -1;
}

void dma_channel_unclaim(uint ch) { claimed &= ~(1u << ch); }

uint32_t mock_dma_claimed(void) { return claimed; }

static void trigger(uint ch)
{
    s_ch[ch].transfer_count = s_reload[ch];
    s_ch[ch].ctrl_trig = s_ch[ch].al1_ctrl | DMA_CH0_CTRL_TRIG_BUSY_BITS;
    if (s_ch[ch].transfer_count == 0u) s_ch[ch].ctrl_trig &= ~DMA_CH0_CTRL_TRIG_BUSY_BITS;
    mock_ud.triggers[ch]++;
}

void dma_channel_configure(uint ch, const dma_channel_config *c, volatile void *write_addr,
                           const volatile void *read_addr, uint transfer_count, bool trigger_now)
{
    s_ch[ch].read_addr = (uintptr_t)read_addr;
    mock_ud.cfg_read[ch] = (uintptr_t)read_addr;
    s_ch[ch].write_addr = (uintptr_t)write_addr;
    s_ch[ch].transfer_count = transfer_count;
    s_reload[ch] = transfer_count;
    s_ch[ch].al1_ctrl = c->ctrl;
    if (trigger_now) trigger(ch);
}

bool dma_channel_is_busy(uint ch) { return (s_ch[ch].ctrl_trig & DMA_CH0_CTRL_TRIG_BUSY_BITS) != 0u; }

void dma_channel_abort(uint ch)
{
    s_ch[ch].ctrl_trig &= ~DMA_CH0_CTRL_TRIG_BUSY_BITS;
    mock_ud.aborts[ch]++;
}

void dma_channel_transfer_from_buffer_now(uint ch, const volatile void *read_addr, uint32_t n)
{
    s_ch[ch].read_addr = (uintptr_t)read_addr;
    s_ch[ch].transfer_count = n;
    s_reload[ch] = n;
    trigger(ch);
}

/* the UART whose DR is at address a, or -1 */
static int dr_of(uintptr_t a)
{
    for (int i = 0; i < 2; i++) {
        if (a == (uintptr_t)&mock_uart_hw[i].dr) return i;
    }
    return -1;
}

static uintptr_t advance(uintptr_t a, uint32_t step, uint32_t ring_bits)
{
    if (ring_bits == 0u) return a + step;
    const uintptr_t m = ((uintptr_t)1 << ring_bits) - 1u;
    return (a & ~m) | ((a + step) & m);
}

/* one transfer of ch if its DREQ allows; true if it moved */
static bool step_ch(uint ch)
{
    dma_channel_hw_t *h = &s_ch[ch];
    const uint32_t ctrl = h->ctrl_trig;
    if (!(ctrl & DMA_CH0_CTRL_TRIG_BUSY_BITS) || !(ctrl & DMA_CH0_CTRL_TRIG_EN_BITS)) return false;
    const uint32_t treq = (ctrl & DMA_CH0_CTRL_TRIG_TREQ_SEL_BITS) >> DMA_CH0_CTRL_TRIG_TREQ_SEL_LSB;
    const uint32_t size = 1u << ((ctrl & DMA_CH0_CTRL_TRIG_DATA_SIZE_BITS) >> DMA_CH0_CTRL_TRIG_DATA_SIZE_LSB);
    const int rd_uart = dr_of(h->read_addr), wr_uart = dr_of(h->write_addr);
    if (treq >= 20u && treq <= 23u) {
        const unsigned u = (treq - 20u) / 2u;
        const bool tx = ((treq - 20u) & 1u) == 0u;
        uart_sync(u);
        if (tx) {
            if (!(mock_uart_hw[u].dmacr & UART_UARTDMACR_TXDMAE_BITS) || M[u].tx_n == 32u) return false;
        } else {
            if (!(mock_uart_hw[u].dmacr & UART_UARTDMACR_RXDMAE_BITS) || M[u].rx_n == 0u) return false;
        }
    } else if (treq != DREQ_FORCE) {
        return false;
    }
    uint32_t v = 0u;
    if (rd_uart >= 0) {
        v = M[rd_uart].rx_n != 0u ? rx_pop((unsigned)rd_uart) : 0u;
        uart_sync((unsigned)rd_uart);
    } else {
        memcpy(&v, (const void *)h->read_addr, size);
    }
    bool retrig = false;
    unsigned retrig_ch = 0u;
    if (wr_uart >= 0) {
        M[wr_uart].tx[(M[wr_uart].tx_head + M[wr_uart].tx_n) % 32u] = (uint8_t)v;
        M[wr_uart].tx_n++;
        uart_sync((unsigned)wr_uart);
    } else {
        for (unsigned c = 0; c < NUM_DMA_CHANNELS; c++) {
            if (h->write_addr == (uintptr_t)&s_ch[c].al1_transfer_count_trig) {
                s_reload[c] = v;
                retrig = true;
                retrig_ch = c;
            }
        }
        if (!retrig) memcpy((void *)h->write_addr, &v, size);
    }
    const uint32_t rb = (ctrl & DMA_CH0_CTRL_TRIG_RING_SIZE_BITS) >> DMA_CH0_CTRL_TRIG_RING_SIZE_LSB;
    const bool ring_w = (ctrl & DMA_CH0_CTRL_TRIG_RING_SEL_BITS) != 0u;
    if (ctrl & DMA_CH0_CTRL_TRIG_INCR_READ_BITS) h->read_addr = advance(h->read_addr, size, ring_w ? 0u : rb);
    if (ctrl & DMA_CH0_CTRL_TRIG_INCR_WRITE_BITS) h->write_addr = advance(h->write_addr, size, ring_w ? rb : 0u);
    h->transfer_count--;
    mock_ud.moved[ch]++;
    if (retrig) trigger(retrig_ch);
    if (h->transfer_count == 0u) {
        h->ctrl_trig &= ~DMA_CH0_CTRL_TRIG_BUSY_BITS;
        const uint32_t chain = (ctrl & DMA_CH0_CTRL_TRIG_CHAIN_TO_BITS) >> DMA_CH0_CTRL_TRIG_CHAIN_TO_LSB;
        if (chain != ch) trigger(chain);
    }
    return true;
}

uint32_t mock_dma_run(void)
{
    uint32_t n = 0u;
    bool moved = true;
    while (moved) {
        moved = false;
        for (uint ch = 0; ch < NUM_DMA_CHANNELS; ch++) {
            if (step_ch(ch)) { moved = true; n++; }
        }
    }
    return n;
}

void mock_uart_dma_reset(void)
{
    memset(mock_uart_hw, 0, sizeof mock_uart_hw);
    memset(s_ch, 0, sizeof s_ch);
    memset(M, 0, sizeof M);
    memset(&mock_ud, 0, sizeof mock_ud);
    claimed = 0u;
    memset(s_reload, 0, sizeof s_reload);
}
