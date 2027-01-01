// SPDX-License-Identifier: MIT
/* Firmware test (docs/m3-design.md §6.3, §12.2; M3-S4): the REAL src/host/uart_host.c on the UART / DMA
 * model of tests/host/mock_uart_dma.c (PL011 FIFOs + error flags, DMA channels with DREQ pacing, ring wrap,
 * chaining and the AL1_TRANS_COUNT_TRIG reload) and the mock IO / PADS blocks, for one board per build
 * (UH_BOARD 0 Pico, 1 RP2040-Zero). Proves:
 *  - pins: the board's UART TX / RX (Pico UART0 GP12 / GP13, Zero UART1 GP4 / GP9, literal hardware.md
 *    numbers) get FUNCSEL UART, RX a pull-up; NO other pad / CTRL register changes (Zero GP3, the second
 *    pad on the UART_RX net, stays as it was);
 *  - divisors: 921600 -> IBRD 3 FBRD 16 (923077 actual), 115200 -> IBRD 26 FBRD 3;
 *  - RX ring: byte-exact delivery of a long random stream read in random pieces, across ring wraps and
 *    (build with -DRF_UART_RX_COUNT=3000u) across DMA count laps (the D-S4.1 lap arithmetic);
 *  - the ring keeps filling with no CPU involvement (a flash park: no uart_host call, no UART register read
 *    by the CPU), up to exactly 2048 B without loss;
 *  - overrun: 2049+ unread bytes -> RF_UART_OVERRUN once, the stale data dropped, later data intact; a
 *    DMA lap during the copy (detected by the re-check after it) -> OVERRUN, nothing delivered;
 *  - RX errors (UARTRIS OE / BE / PE / FE) counted once each and cleared, incl. a real RX FIFO overflow;
 *  - TX queue: 2 entries, append to the newest unstarted entry, an ACK never refused behind a response,
 *    refusal only when both are taken and the newest cannot hold it, wire order preserved;
 *  - baud switch only when the TX side is idle (queue, DMA, FIFO), never with bytes in the FIFO;
 *  - flush_rx drops FIFO + ring + error flags (also at init: garbage of the RX pin switch); DMA channel claim
 *    failure releases what it claimed;
 *  - review fixes (§15.11): every word a DMA channel READS from memory (the RX reload's count) lies in
 *    writable memory (/proc/self/maps: a const object would be in a read-only mapping here and in flash
 *    on the target, read by the DMA at a lap end during an XIP-off flash op); init lets core0's boot
 *    bytes still in the TX FIFO out before uart_init resets the UART (and never spins on a disabled one);
 *    log entries (rf_uart_host_write_log) are never appended to and rf_uart_host_drop_log cuts one in
 *    flight (DMA abort) or queued, keeping PN532 entries and their order. */
#define _DEFAULT_SOURCE
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#include "mock_uart_dma.h"
#include "hardware/gpio.h"
#include "rf_board.h"
#include "uart_host.h"

#ifndef UH_BOARD
#define UH_BOARD 0
#endif

static int g_fail, g_checks;
#define CHECK(c, ...)                                                    \
    do {                                                                 \
        g_checks++;                                                      \
        if (!(c)) {                                                      \
            g_fail++;                                                    \
            if (g_fail <= 40) {                                          \
                printf("FAIL %s:%d: ", __FILE__, __LINE__);              \
                printf(__VA_ARGS__);                                     \
                printf("\n");                                            \
            }                                                            \
        }                                                                \
    } while (0)

static union { pwm_hw_t hw; uint8_t raw[0x2000]; } s_pwm;
static union { io_bank0_hw_t hw; uint8_t raw[0x2000]; } s_io;
static union { pads_bank0_hw_t hw; uint8_t raw[0x2000]; } s_pads;
pwm_hw_t *const mock_pwm_hw = &s_pwm.hw;
io_bank0_hw_t *const mock_io_bank0_hw = &s_io.hw;
pads_bank0_hw_t *const mock_pads_bank0_hw = &s_pads.hw;

static unsigned U_IDX;   /* the board's UART instance */

static uint32_t rng = 0x12345678u;
static uint32_t rnd(void)
{
    rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
    return rng;
}

/* the host sends n bytes; the DMA runs whenever the 32-byte FIFO fills, and at the end */
static void host_send(const uint8_t *b, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        if (!mock_uart_rx_push(U_IDX, b[i])) {
            mock_dma_run();
            CHECK(mock_uart_rx_push(U_IDX, b[i]), "push after DMA run (fifo %u dmacr %x cr %x rx_bytes %u)",
                  mock_uart_rx_fifo(U_IDX), (unsigned)mock_uart_hw[U_IDX].dmacr, (unsigned)mock_uart_hw[U_IDX].cr,
                  (unsigned)rf_uart_host_stats()->rx_bytes);
        }
    }
    mock_dma_run();
}

static void tx_drain(void)
{
    for (int g = 0; g < 10000; g++) {
        mock_dma_run();
        mock_uart_tx_shift(U_IDX, 32u);
        (void)rf_uart_host_poll();
        if (rf_uart_host_tx_idle()) return;
    }
    CHECK(0, "TX never drained");
}

static uint32_t s_hook_at;
static void hook_lap(uint32_t call)
{
    if (call != s_hook_at) return;
    static uint8_t junk[2100];
    for (uint32_t i = 0; i < sizeof junk; i++) junk[i] = (uint8_t)(0xA0u + i);
    host_send(junk, sizeof junk);
}

/* the RX pin's switch to the UART function can clock in garbage before the DMA runs: init must flush it */
static void hook_glitch(uint32_t call)
{
    if (call != s_hook_at) return;
    (void)mock_uart_rx_push(U_IDX, 0x00u);
    (void)mock_uart_rx_push(U_IDX, 0xF0u);
    (void)mock_uart_rx_push(U_IDX, 0xFFu);
}

/* the mapping holding address a is writable (rw-p): /proc/self/maps; -1 if a is in no mapping */
static int addr_writable(uintptr_t a)
{
    FILE *f = fopen("/proc/self/maps", "r");
    if (f == (FILE *)0) return -1;
    char line[512];
    int r = -1;
    while (fgets(line, sizeof line, f) != (char *)0) {
        unsigned long lo = 0, hi = 0;
        char perm[8] = { 0 };
        if (sscanf(line, "%lx-%lx %7s", &lo, &hi, perm) != 3) continue;
        if (a >= (uintptr_t)lo && a < (uintptr_t)hi) {
            r = perm[1] == 'w' ? 1 : 0;
            break;
        }
    }
    fclose(f);
    return r;
}

static const uint32_t s_probe_const = 0x12345678u;   /* the check's own control: a const object is read-only */
static uint32_t s_probe_var = 0x12345678u;

int main(void)
{
    mock_uart_dma_reset();
    rf_board_select(UH_BOARD ? RF_BOARD_ZERO : RF_BOARD_PICO, RF_BOARD_SRC_FORCED);
    const unsigned exp_tx = UH_BOARD ? 4u : 12u, exp_rx = UH_BOARD ? 9u : 13u, exp_idx = UH_BOARD ? 1u : 0u;
    CHECK(rf_board.uart_tx == exp_tx && rf_board.uart_rx == exp_rx && rf_board.uart_index == exp_idx,
          "board UART pins %u/%u idx %u", rf_board.uart_tx, rf_board.uart_rx, rf_board.uart_index);
    U_IDX = exp_idx;
    /* a recognisable state in every pad / CTRL register */
    for (unsigned g = 0; g < 30u; g++) {
        s_pads.hw.io[g] = 0x56u + g;
        s_io.hw.io[g].ctrl = 0x1fu | (g << 8);
    }
    uint32_t pads0[30], ctrl0[30];
    for (unsigned g = 0; g < 30u; g++) { pads0[g] = s_pads.hw.io[g]; ctrl0[g] = s_io.hw.io[g].ctrl; }

    /* ---- DMA claim failure: nothing kept, no UART touched */
    mock_ud.claim_limit = 2u;
    CHECK(!rf_uart_host_init(RF_UART_BAUD_DEFAULT), "init with 2 free DMA channels must fail");
    CHECK(mock_dma_claimed() == 0u, "claimed channels released (mask %x)", mock_dma_claimed());
    CHECK(mock_ud.inits == 0u, "UART not initialised on a failed claim");
    mock_ud.claim_limit = 0u;
    CHECK(rf_uart_host_read((uint8_t[4]){0}, 4u, (uint8_t *)0) == 0u, "read before init");
    CHECK(!rf_uart_host_tx_room(1u), "no TX space before init");
    CHECK(!rf_uart_host_write((const uint8_t *)"x", 1u), "write before init refused");

    /* ---- review fix: a disabled UART holding TX FIFO bytes never drains (the SDK's uart_tx_wait_blocking
     * would spin forever): init must not wait on it. A child process (one successful init per process). */
    {
        fflush(stdout);
        const pid_t pid = fork();
        if (pid == 0) {
            (void)uart_init(UH_BOARD ? uart1 : uart0, 115200u);
            const bool pushed = mock_uart_tx_push(U_IDX, 0x41u);
            mock_uart_hw[U_IDX].cr = 0u;               /* disabled with a byte in the TX FIFO */
            const bool ok = rf_uart_host_init(RF_UART_BAUD_DEFAULT);
            _exit(pushed && ok && mock_ud.tx_wait_hang == 0u ? 0 : 1);
        }
        int st = 0;
        CHECK(pid > 0 && waitpid(pid, &st, 0) == pid && WIFEXITED(st) && WEXITSTATUS(st) == 0,
              "init on a disabled UART holding TX bytes does not wait on it (child status %d)", st);
    }

    /* ---- review fix: core0 (main.c, D-S4.5) left its last boot line in the TX FIFO of the enabled UART;
     * init must let it out before uart_init resets the UART (the FIFO is lost in the reset) */
    (void)uart_init(UH_BOARD ? uart1 : uart0, 115200u);
    mock_ud.inits = 0u;
    static const char banner[] = "# metronome: PASS\r\n";
    for (unsigned i = 0; i < sizeof banner - 1u; i++) CHECK(mock_uart_tx_push(U_IDX, (uint8_t)banner[i]), "push");
    const uint32_t wb0 = mock_ud.wire_n[U_IDX];

    /* ---- init (garbage arrives after the pin switch, before the RX DMA is set up: flushed) */
    s_hook_at = mock_ud.hw_addr_calls + 1u;
    mock_ud.on_hw_addr = hook_glitch;
    CHECK(rf_uart_host_init(RF_UART_BAUD_DEFAULT), "init");
    mock_ud.on_hw_addr = 0;
    CHECK(mock_ud.wire_n[U_IDX] - wb0 == sizeof banner - 1u &&
              memcmp(&mock_ud.wire[U_IDX][wb0], banner, sizeof banner - 1u) == 0,
          "core0's boot bytes in the TX FIFO sent before the UART reset (%u of %u on the wire)",
          (unsigned)(mock_ud.wire_n[U_IDX] - wb0), (unsigned)(sizeof banner - 1u));
    CHECK(mock_ud.tx_waits == 1u && mock_ud.tx_wait_hang == 0u, "one TX drain wait, never on a disabled UART");
    /* review fix: nothing a DMA channel reads from memory lives in a read-only (flash) object */
    CHECK(addr_writable((uintptr_t)&s_probe_const) == 0 && addr_writable((uintptr_t)&s_probe_var) == 1,
          "control: const -> read-only mapping, variable -> writable");
    {
        unsigned mem_src = 0u;
        for (unsigned ch = 0; ch < NUM_DMA_CHANNELS; ch++) {
            if (!(mock_dma_claimed() & (1u << ch))) continue;
            const uintptr_t a = mock_ud.cfg_read[ch];
            if (a == (uintptr_t)&mock_uart_hw[U_IDX].dr || a == 0u) continue;   /* UARTDR, or set per transfer */
            if (a >= (uintptr_t)&mock_ud && a < (uintptr_t)(&mock_ud + 1)) continue;
            mem_src++;
            CHECK(addr_writable(a) == 1, "DMA ch%u reads %p from a read-only (flash on the target) object", ch,
                  (void *)a);
        }
        CHECK(mem_src >= 1u, "the RX reload reads its count from memory (%u)", mem_src);
    }
    mock_dma_run();
    {
        uint8_t g[8], gf = 0xFFu;
        const uint32_t gn = rf_uart_host_read(g, sizeof g, &gf);
        CHECK(gn == 0u && gf == 0u && mock_uart_rx_fifo(U_IDX) == 0u, "init flushed the pin-switch garbage (n %u)",
              (unsigned)gn);
    }
    CHECK(__builtin_popcount(mock_dma_claimed()) == 3, "three DMA channels (mask %x)", mock_dma_claimed());
    CHECK(mock_uart_hw[U_IDX].ibrd == 3u && mock_uart_hw[U_IDX].fbrd == 16u, "921600 divisors %u/%u",
          (unsigned)mock_uart_hw[U_IDX].ibrd, (unsigned)mock_uart_hw[U_IDX].fbrd);
    CHECK(rf_uart_host_stats()->baud == 923076u, "actual baud %u", (unsigned)rf_uart_host_stats()->baud);
    CHECK(mock_uart_hw[1u - U_IDX].cr == 0u, "the other UART untouched");
    CHECK((s_io.hw.io[exp_tx].ctrl & 0x1fu) == GPIO_FUNC_UART && (s_io.hw.io[exp_rx].ctrl & 0x1fu) == GPIO_FUNC_UART,
          "TX/RX funcsel UART");
    CHECK((s_pads.hw.io[exp_rx] & (PADS_BANK0_GPIO0_PUE_BITS | PADS_BANK0_GPIO0_PDE_BITS)) == PADS_BANK0_GPIO0_PUE_BITS,
          "RX pull-up only");
    for (unsigned g = 0; g < 30u; g++) {
        if (g == exp_tx || g == exp_rx) continue;
        CHECK(s_pads.hw.io[g] == pads0[g] && s_io.hw.io[g].ctrl == ctrl0[g], "GP%u untouched", g);
    }
    CHECK(rf_uart_host_init(RF_UART_BAUD_DEFAULT), "second init is a no-op");
    CHECK(mock_ud.inits == 1u, "UART initialised once");

    /* ---- basic RX */
    uint8_t buf[4096], flags = 0xFFu;
    host_send((const uint8_t *)"hello", 5u);
    CHECK(rf_uart_host_rx_pending() == 5u, "pending 5");
    uint32_t n = rf_uart_host_read(buf, sizeof buf, &flags);
    CHECK(n == 5u && memcmp(buf, "hello", 5) == 0 && flags == 0u, "read hello (n %u flags %u)", n, flags);
    CHECK(rf_uart_host_read(buf, sizeof buf, &flags) == 0u && flags == 0u, "nothing more");

    /* ---- long random stream, random read sizes: ring wraps (and count laps with a small reload) */
    {
        static uint8_t src[40000];
        for (uint32_t i = 0; i < sizeof src; i++) src[i] = (uint8_t)rnd();
        uint32_t sent = 0u, got = 0u, bad = 0u;
        static uint8_t dst[40000];
        for (uint32_t guard = 0; got < sizeof src && guard < 100000u; guard++) {
            if (sent < sizeof src) {
                uint32_t k = 1u + rnd() % 700u;
                if (k > sizeof src - sent) k = (uint32_t)sizeof src - sent;
                if (k > 2048u - (sent - got)) k = 2048u - (sent - got);   /* never overrun here */
                host_send(src + sent, k);
                sent += k;
            }
            uint32_t m = 1u + rnd() % 900u;
            uint32_t r = rf_uart_host_read(dst + got, m, &flags);
            if (flags != 0u) bad++;
            got += r;
            CHECK(r <= m, "read more than max");
        }
        CHECK(got == sizeof src, "stream complete (%u of %u)", got, (unsigned)sizeof src);
        CHECK(bad == 0u, "no overrun flags in the stream (%u)", bad);
        CHECK(memcmp(src, dst, sizeof src) == 0, "stream byte-exact over %u bytes", (unsigned)sizeof src);
#if defined(RF_UART_RX_COUNT)
        CHECK(rf_uart_host_stats()->reloads == (5u + 40000u) / RF_UART_RX_COUNT, "count laps %u",
              (unsigned)rf_uart_host_stats()->reloads);
#endif
    }

    /* ---- flash park: the DMA fills the ring with no CPU (no uart_host call), up to exactly 2048 B */
    {
        static uint8_t src[2048], dst[2048];
        for (uint32_t i = 0; i < sizeof src; i++) src[i] = (uint8_t)(i * 7u + 3u);
        const uint32_t cpu0 = mock_ud.cpu_reads;
        host_send(src, 2048u);
        CHECK(mock_uart_rx_fifo(U_IDX) == 0u, "the DMA emptied the RX FIFO during the park");
        CHECK(mock_ud.cpu_reads == cpu0, "no CPU read of UARTDR");
        n = rf_uart_host_read(dst, sizeof dst, &flags);
        CHECK(n == 2048u && flags == 0u && memcmp(src, dst, 2048u) == 0, "2048 B parked, intact (n %u fl %u)", n,
              flags);
    }

    /* ---- overrun: 2049 unread bytes */
    {
        static uint8_t src[2049];
        memset(src, 0x33, sizeof src);
        const uint32_t o0 = rf_uart_host_overruns();
        host_send(src, sizeof src);
        n = rf_uart_host_read(buf, sizeof buf, &flags);
        CHECK(n == 0u && flags == RF_UART_OVERRUN, "overrun reported (n %u fl %u)", n, flags);
        CHECK(rf_uart_host_overruns() == o0 + 1u, "overrun counted");
        host_send((const uint8_t *)"0123456789", 10u);
        n = rf_uart_host_read(buf, sizeof buf, &flags);
        CHECK(n == 10u && flags == 0u && memcmp(buf, "0123456789", 10) == 0, "data after the overrun intact");
    }

    /* ---- the DMA laps the ring while the bytes are being copied: re-check after the copy */
    {
        host_send((const uint8_t *)"abcdef", 6u);
        s_hook_at = mock_ud.hw_addr_calls + 2u;   /* read(): wr_update, copy, wr_update <- here */
        mock_ud.on_hw_addr = hook_lap;
        n = rf_uart_host_read(buf, sizeof buf, &flags);
        mock_ud.on_hw_addr = 0;
        CHECK(n == 0u && flags == RF_UART_OVERRUN, "lap during copy -> overrun, nothing delivered (n %u fl %u)",
              n, flags);
        host_send((const uint8_t *)"xyz", 3u);
        n = rf_uart_host_read(buf, sizeof buf, &flags);
        CHECK(n == 3u && flags == 0u && memcmp(buf, "xyz", 3) == 0, "after the lap");
    }

    /* ---- RX errors from UARTRIS */
    {
        (void)rf_uart_host_poll();
        const rf_uart_host_stats_t *s = rf_uart_host_stats();
        const uint32_t fe0 = s->err_fe, be0 = s->err_be, pe0 = s->err_pe, oe0 = s->err_oe;
        mock_uart_rx_error(U_IDX, UART_UARTRIS_FERIS_BITS | UART_UARTRIS_BERIS_BITS);
        CHECK(rf_uart_host_poll() == 2u, "FE + BE seen");
        CHECK(rf_uart_host_poll() == 0u, "cleared via UARTICR");
        mock_uart_rx_error(U_IDX, UART_UARTRIS_PERIS_BITS);
        CHECK(rf_uart_host_poll() == 1u, "PE seen");
        /* a real FIFO overflow: 33 bytes with the DMA not running */
        for (unsigned i = 0; i < 33u; i++) (void)mock_uart_rx_push(U_IDX, (uint8_t)i);
        CHECK(rf_uart_host_poll() == 1u, "OE from a full RX FIFO");
        CHECK(s->err_fe == fe0 + 1u && s->err_be == be0 + 1u && s->err_pe == pe0 + 1u && s->err_oe == oe0 + 1u,
              "per-flag counters");
        CHECK(rf_uart_host_errors() == s->err_fe + s->err_be + s->err_pe + s->err_oe, "errors() sum");
        mock_dma_run();
        (void)rf_uart_host_read(buf, sizeof buf, &flags);
    }

    /* ---- flush_rx: FIFO + ring + error flags */
    {
        host_send((const uint8_t *)"stale", 5u);
        for (unsigned i = 0; i < 7u; i++) (void)mock_uart_rx_push(U_IDX, 0xEEu);   /* still in the FIFO */
        mock_uart_rx_error(U_IDX, UART_UARTRIS_BERIS_BITS);
        rf_uart_host_flush_rx();
        CHECK(mock_uart_rx_fifo(U_IDX) == 0u, "FIFO drained");
        CHECK(rf_uart_host_rx_pending() == 0u, "ring dropped");
        CHECK(rf_uart_host_poll() == 0u, "break flag cleared by the flush");
        CHECK((mock_uart_hw[U_IDX].dmacr & UART_UARTDMACR_RXDMAE_BITS) != 0u, "RX DMA re-enabled");
        host_send((const uint8_t *)"ok", 2u);
        n = rf_uart_host_read(buf, sizeof buf, &flags);
        CHECK(n == 2u && memcmp(buf, "ok", 2) == 0, "fresh bytes after flush");
    }

    /* ---- TX queue */
    {
        uint8_t big[512], resp[275], ack[6] = { 0x00, 0x00, 0xFF, 0x00, 0xFF, 0x00 };
        for (unsigned i = 0; i < sizeof big; i++) big[i] = (uint8_t)(i ^ 0x5Au);
        for (unsigned i = 0; i < sizeof resp; i++) resp[i] = (uint8_t)(i + 1u);
        const uint32_t w0 = mock_ud.wire_n[U_IDX];
        const rf_uart_host_stats_t *s = rf_uart_host_stats();
        const uint32_t ref0 = s->tx_refused, fr0 = s->tx_frames;
        CHECK(!rf_uart_host_write(big, 0u), "0 B refused");
        uint8_t over[513] = { 0 };
        CHECK(!rf_uart_host_write(over, 513u), "513 B refused");
        CHECK(rf_uart_host_tx_empty() && rf_uart_host_tx_idle(), "idle before");
        CHECK(!rf_uart_host_tx_room(0u) && !rf_uart_host_tx_room(513u) && rf_uart_host_tx_room(512u),
              "one full frame fits, invalid lengths refused");
        CHECK(rf_uart_host_write(resp, sizeof resp), "response (entry 1, started at once)");
        CHECK(rf_uart_host_tx_room(512u), "a full second slot is free");
        CHECK(rf_uart_host_write(ack, 6u), "ACK behind a response (entry 2)");
        CHECK(rf_uart_host_tx_room(506u) && !rf_uart_host_tx_room(507u), "only second slot slack is free");
        CHECK(rf_uart_host_write(resp, sizeof resp), "second response appended to the unstarted entry 2");
        CHECK(rf_uart_host_write(ack, 6u), "second ACK appended (6 + 275 + 6 <= 512)");
        CHECK(!rf_uart_host_write(big, 300u), "both entries taken, no room: refused");
        CHECK(s->tx_refused == ref0 + 3u, "refusals counted (%u)", (unsigned)(s->tx_refused - ref0));
        CHECK(!rf_uart_host_tx_empty() && !rf_uart_host_tx_idle(), "busy");
        CHECK(rf_uart_host_set_baud(RF_UART_BAUD_SLOW) == 0u, "baud refused while TX busy");
        tx_drain();
        CHECK(s->tx_frames == fr0 + 2u, "two DMA transfers (%u)", (unsigned)(s->tx_frames - fr0));
        const uint8_t *w = &mock_ud.wire[U_IDX][w0];
        CHECK(mock_ud.wire_n[U_IDX] - w0 == 275u + 6u + 275u + 6u, "wire bytes %u", mock_ud.wire_n[U_IDX] - w0);
        CHECK(memcmp(w, resp, 275u) == 0 && memcmp(w + 275, ack, 6u) == 0 && memcmp(w + 281, resp, 275u) == 0 &&
                  memcmp(w + 556, ack, 6u) == 0, "wire order");
        /* DMA done, FIFO not shifted: tx_empty but not tx_idle */
        CHECK(rf_uart_host_write(ack, 6u), "one more ACK");
        mock_dma_run();
        (void)rf_uart_host_poll();
        CHECK(rf_uart_host_tx_empty(), "queue empty once the DMA is done");
        CHECK(!rf_uart_host_tx_idle(), "FIFO still holds bytes: not idle");
        CHECK(rf_uart_host_set_baud(RF_UART_BAUD_SLOW) == 0u, "baud refused with bytes in the FIFO");
        mock_uart_tx_shift(U_IDX, 32u);
        CHECK(rf_uart_host_set_baud(RF_UART_BAUD_SLOW) == 115176u, "115200 applied when idle");
        CHECK(mock_uart_hw[U_IDX].ibrd == 26u && mock_uart_hw[U_IDX].fbrd == 3u, "115200 divisors");
        CHECK(mock_ud.baud_change_tx_busy == 0u, "never re-clocked with TX bytes in flight");
        CHECK(rf_uart_host_set_baud(RF_UART_BAUD_DEFAULT) == 923076u, "back to 921600");
        /* a full 512 B frame */
        CHECK(rf_uart_host_write(big, 512u), "512 B frame");
        tx_drain();
        CHECK(memcmp(&mock_ud.wire[U_IDX][mock_ud.wire_n[U_IDX] - 512u], big, 512u) == 0, "512 B on the wire");
        /* ---- review fix: log entries (diagnostics) are cut when a PN532 host starts talking */
        {
            uint8_t log[200], ack2[6] = { 0x00, 0x00, 0xFF, 0x00, 0xFF, 0x00 };
            for (unsigned i = 0; i < sizeof log; i++) log[i] = (uint8_t)('a' + i % 26u);
            const uint32_t cut0 = s->tx_log_cut, wl0 = mock_ud.wire_n[U_IDX];
            CHECK(rf_uart_host_write_log(log, sizeof log), "log entry (started at once)");
            mock_dma_run();                                   /* the DMA fills the 32 B TX FIFO */
            mock_uart_tx_shift(U_IDX, 10u);                   /* 10 B on the wire */
            mock_dma_run();
            CHECK(rf_uart_host_drop_log() == sizeof log - 10u - 32u, "in-flight log entry cut: %u B not sent",
                  (unsigned)(s->tx_log_cut - cut0));
            CHECK(rf_uart_host_tx_empty(), "queue empty after the cut");
            CHECK(rf_uart_host_write(ack2, 6u), "ACK");
            tx_drain();
            CHECK(mock_ud.wire_n[U_IDX] - wl0 == 10u + 32u + 6u &&
                      memcmp(&mock_ud.wire[U_IDX][wl0], log, 42u) == 0 &&
                      memcmp(&mock_ud.wire[U_IDX][wl0 + 42u], ack2, 6u) == 0,
                  "wire: 10 B sent + the 32 B FIFO, then the ACK (%u B)", (unsigned)(mock_ud.wire_n[U_IDX] - wl0));
            /* a queued (unstarted) log entry behind a PN532 frame is dropped; the frame stays; a frame is
             * never appended to a log entry */
            const uint32_t wl1 = mock_ud.wire_n[U_IDX];
            CHECK(rf_uart_host_write(resp, sizeof resp), "response (started)");
            CHECK(rf_uart_host_write_log(log, 50u), "log entry queued behind it");
            CHECK(!rf_uart_host_tx_room(1u), "host frames cannot share a log entry");
            CHECK(rf_uart_host_write(ack2, 6u) == false, "no append to a log entry: both entries taken");
            CHECK(rf_uart_host_drop_log() == 50u, "queued log entry dropped");
            CHECK(rf_uart_host_write(ack2, 6u), "ACK takes the freed entry");
            tx_drain();
            CHECK(mock_ud.wire_n[U_IDX] - wl1 == 275u + 6u && memcmp(&mock_ud.wire[U_IDX][wl1 + 275u], ack2, 6u) == 0,
                  "wire: response + ACK, no log text (%u B)", (unsigned)(mock_ud.wire_n[U_IDX] - wl1));
            CHECK(rf_uart_host_drop_log() == 0u && s->tx_log_cut == cut0 + 158u + 50u, "nothing else to cut");
            CHECK(mock_ud.aborts[0] + mock_ud.aborts[1] + mock_ud.aborts[2] + mock_ud.aborts[3] == 1u,
                  "one DMA abort");
        }
        /* RX still works after the baud switches */
        host_send((const uint8_t *)"\x55\x55\x00\x00", 4u);
        n = rf_uart_host_read(buf, sizeof buf, &flags);
        CHECK(n == 4u && buf[0] == 0x55u && buf[3] == 0x00u, "wake-up preamble bytes pass through");
    }

    printf("%s: %d checks, %d failures\n", __FILE__, g_checks, g_fail);
    return g_fail != 0;
}
