// SPDX-License-Identifier: MIT
/* Host tests for proto/host_select.c (FR-HOST-1 / BEH-HOST-1).
 *
 * Both boards (docs/board-design.md §5): check_boards() selects each
 * rf_board_table row (rf_board_select, asserting the active row really
 * switched: rf_board.id) and wires a modelled host to the shield nets at
 * LITERAL per-board GPIO numbers typed from hardware.md §2.1 (never taken
 * from rf_board), with every other GPIO level and IO_BANK0 INTR nibble
 * random. The firmware side takes its pins from rf_host_pins(&rf_board)
 * (src/board/rf_board_derive.c, the function src/hal/host_detect.c uses)
 * and samples them the way host_detect.c does (pad level bit `pin` of
 * GPIO_IN, latch nibble INTR[pin / 8] >> 4 (pin % 8)); the classification
 * must be the wired host on both boards. A row that does not switch, or a
 * derivation that picks another pin, fails here. host_detect.c's SDK calls
 * themselves (gpio_init / pulls / sleep) are not compiled on the host. */
#include <stdio.h>
#include <stdlib.h>

#include "host_select.h"
#include "rf_board.h"
#include "rf_board_derive.h"

static int fails;
#define EXPECT(cond) do { if (!(cond)) { printf("  FAIL %s:%d %s\n", __FILE__, __LINE__, #cond); fails++; } } while (0)

static rf_transport_t st(int rx, int sda, int scl, int cs)
{
    rf_host_levels_t lv = { rx, sda, scl, cs };
    return rf_host_classify_static(&lv);
}

static rf_transport_t act(int rxf, int sda, int scl, int csf, int sck)
{
    rf_host_edges_t e = { rxf, sda, scl, csf, sck };
    return rf_host_classify_activity(&e);
}

/* ---- both boards: pads + INTR latches ---- */
#define IRQ_EDGE_FALL 0x4u   /* IO_BANK0 INTR nibble (RP2040 §2.19.6), typed here */
#define IRQ_EDGE_RISE 0x8u
static uint32_t g_rng = 0x51u;
static uint32_t rnd(void)
{
    g_rng ^= g_rng << 13;
    g_rng ^= g_rng >> 17;
    g_rng ^= g_rng << 5;
    return g_rng;
}
enum { H_NONE, H_UART, H_I2C, H_SPI };
static const rf_transport_t k_want[4] = { RF_TRANSPORT_NONE, RF_TRANSPORT_UART, RF_TRANSPORT_I2C,
                                          RF_TRANSPORT_SPI };

/* The shield's host nets per board, hardware.md §2.1 typed literally:
 * UART_RX, I2C_SDA, I2C_SCL, SPI CS, SPI SCK (Pico / Zero GPIO). */
typedef struct { unsigned uart_rx, sda, scl, cs, sck; } host_nets_t;
static const host_nets_t k_nets[RF_BOARD_COUNT] = {
    [RF_BOARD_PICO] = { 13, 10, 27, 1, 6 },   /* Rev B6 routed map (2026-12-11) */
    [RF_BOARD_ZERO] = { 9, 6, 15, 13, 10 },
};
/* Every GPIO of the board on each of those nets (hardware.md §2.1 Rev B6:
 * "Zero GP3 (pad 4) is tied to UART_RX: it shares a pad with Pico pin 17,
 * so on a Zero it must stay an input (Hi-Z) and UART1 RX on GP9 does the
 * receiving"). A second GPIO on a net must be pull-less (reset default:
 * pull-down), or it fights the detection pull-up and loads the host. */
static const struct { unsigned n, g[2]; } k_net_gpios[RF_BOARD_COUNT][5] = {
    [RF_BOARD_PICO] = { { 1, { 13 } }, { 1, { 10 } }, { 1, { 27 } }, { 1, { 1 } }, { 1, { 6 } } },
    [RF_BOARD_ZERO] = { { 2, { 9, 3 } }, { 1, { 6 } }, { 1, { 15 } }, { 1, { 13 } }, { 1, { 10 } } },
};
/* our own outputs / RF inputs per board (hardware.md §2.1): UART_TX, MOD,
 * BUSY, RGB, CARR_A, CARR_B (nets; the Zero's are swapped vs PWM channels),
 * DAC, RX_TAG, RX_READER */
static const unsigned k_own[RF_BOARD_COUNT][9] = {
    [RF_BOARD_PICO] = { 12, 9, 11, 20, 18, 19, 26, 15, 14 },
    [RF_BOARD_ZERO] = { 4, 8, 5, 27, 29, 28, 14, 0, 1 },
};
static bool pad(uint32_t gpio_in, unsigned g) { return (gpio_in >> g) & 1u; }
static uint32_t raw_events(const uint32_t intr[4], unsigned g) { return (intr[g / 8u] >> (4u * (g % 8u))) & 0xfu; }

static void set_level(uint32_t *gpio_in, unsigned g, bool hi)
{
    *gpio_in = (*gpio_in & ~(1u << g)) | ((uint32_t)hi << g);
}
static void set_edges(uint32_t intr[4], unsigned g, uint32_t nib)
{
    const unsigned sh = 4u * (g % 8u);
    intr[g / 8u] = (intr[g / 8u] & ~(0xfu << sh)) | (nib << sh);
}

static void check_boards(void)
{
    unsigned runs = 0;
    for (int b = 0; b < RF_BOARD_COUNT; b++) {
        rf_board_select((rf_board_id_t)b, RF_BOARD_SRC_FORCED);
        EXPECT(rf_board.id == (rf_board_id_t)b);   /* the active row switched */
        /* firmware side: host_detect.c's derivation */
        unsigned pins[RF_HOST_PIN_COUNT];
        rf_host_pins(&rf_board, pins);
        const unsigned d_rx = pins[RF_HOST_PIN_UART_RX], d_sda = pins[RF_HOST_PIN_I2C_SDA],
                       d_scl = pins[RF_HOST_PIN_I2C_SCL], d_cs = pins[RF_HOST_PIN_SPI_CS],
                       d_sck = pins[RF_HOST_PIN_SPI_SCK];
        /* hardware side: literal nets */
        const host_nets_t *n = &k_nets[b];
        const unsigned nets[5] = { n->uart_rx, n->sda, n->scl, n->cs, n->sck };
        for (unsigned i = 0; i < 5; i++) {
            EXPECT(pins[i] == nets[i]);
            EXPECT(pins[i] < 30u && pins[i] != RF_BOARD_ID_PIN && pins[i] != RF_BOARD_ID2_PIN);
            for (unsigned j = i + 1; j < 5; j++) EXPECT(pins[i] != pins[j]);
            /* never one of our own outputs / RF inputs */
            for (unsigned k = 0; k < 9; k++) EXPECT(pins[i] != k_own[b][k]);
        }
        /* pad plan on the host nets (rf_board_init step 6, then
         * host_detect.c): the sampled pin gets the detection pulls, every
         * other GPIO on the same net must be in rf_board_hiz_inputs (no
         * pull, never driven); Hi-Z pins are never sampled or own pins */
        {
            const uint32_t hiz = rf_board_hiz_inputs(&rf_board);
            unsigned extra = 0;
            for (unsigned i = 0; i < 5; i++) {
                unsigned pulled = 0;
                for (unsigned k = 0; k < k_net_gpios[b][i].n; k++) {
                    const unsigned g = k_net_gpios[b][i].g[k];
                    if (g == pins[i]) {
                        pulled++;
                        EXPECT(!((hiz >> g) & 1u));
                    } else {
                        EXPECT((hiz >> g) & 1u);   /* else its reset pull-down fights the pull-up */
                        extra++;
                    }
                }
                EXPECT(pulled == 1u);
            }
            EXPECT((unsigned)__builtin_popcount(hiz) == extra);   /* nothing else is made Hi-Z */
            for (unsigned k = 0; k < 9; k++) EXPECT(!((hiz >> k_own[b][k]) & 1u));
            EXPECT(b != RF_BOARD_ZERO || hiz == (1u << 3));
        }
        for (unsigned it = 0; it < 400; it++) {
            const unsigned h = it % 4u;
            /* static phase, pull-downs: the host's idle-high lines on its nets */
            uint32_t gpio_in = rnd() & 0x3FFFFFFFu;
            for (unsigned i = 0; i < 5; i++) set_level(&gpio_in, nets[i], false);
            if (h == H_UART) set_level(&gpio_in, n->uart_rx, true);
            if (h == H_I2C) { set_level(&gpio_in, n->sda, true); set_level(&gpio_in, n->scl, true); }
            if (h == H_SPI) set_level(&gpio_in, n->cs, true);
            rf_host_levels_t lv = { pad(gpio_in, d_rx), pad(gpio_in, d_sda), pad(gpio_in, d_scl),
                                    pad(gpio_in, d_cs) };
            EXPECT(rf_host_classify_static(&lv) == k_want[h]);
            /* activity phase, pull-ups: the host's traffic signature on its nets */
            uint32_t intr[4];
            for (unsigned r = 0; r < 4; r++) intr[r] = rnd();
            intr[3] &= 0x00FFFFFFu;
            for (unsigned i = 0; i < 5; i++) set_edges(intr, nets[i], 0u);
            if (h == H_UART) set_edges(intr, n->uart_rx, IRQ_EDGE_FALL | (rnd() & IRQ_EDGE_RISE));
            if (h == H_I2C) {
                set_edges(intr, n->sda, IRQ_EDGE_FALL | IRQ_EDGE_RISE);
                set_edges(intr, n->scl, (rnd() & 1u) ? IRQ_EDGE_RISE : IRQ_EDGE_FALL | IRQ_EDGE_RISE);
            }
            if (h == H_SPI) {
                set_edges(intr, n->cs, IRQ_EDGE_FALL);
                set_edges(intr, n->sck, IRQ_EDGE_FALL | IRQ_EDGE_RISE);
            }
            const uint32_t any = IRQ_EDGE_FALL | IRQ_EDGE_RISE;
            rf_host_edges_t ed = {
                .uart_rx_fall = raw_events(intr, d_rx) & IRQ_EDGE_FALL,
                .i2c_sda_edge = raw_events(intr, d_sda) & any,
                .i2c_scl_edge = raw_events(intr, d_scl) & any,
                .spi_cs_fall = raw_events(intr, d_cs) & IRQ_EDGE_FALL,
                .spi_sck_edge = raw_events(intr, d_sck) & any,
            };
            EXPECT(rf_host_classify_activity(&ed) == k_want[h]);
            runs++;
        }
    }
    printf("test_host_select: %u modelled boots per board x %d boards\n", runs / (unsigned)RF_BOARD_COUNT,
           (int)RF_BOARD_COUNT);
}

int main(void)
{
    /* static: nothing attached */
    EXPECT(st(0, 0, 0, 0) == RF_TRANSPORT_NONE);
    /* exactly one interface idle-high */
    EXPECT(st(1, 0, 0, 0) == RF_TRANSPORT_UART);
    EXPECT(st(0, 1, 1, 0) == RF_TRANSPORT_I2C);
    EXPECT(st(0, 0, 0, 1) == RF_TRANSPORT_SPI);
    /* one I2C line high is not a bus (stuck/partial wiring) */
    EXPECT(st(0, 1, 0, 0) == RF_TRANSPORT_NONE);
    EXPECT(st(0, 0, 1, 0) == RF_TRANSPORT_NONE);
    /* ambiguous: e.g. on-board I2C pull-ups fitted + UART host */
    EXPECT(st(1, 1, 1, 0) == RF_TRANSPORT_NONE);
    EXPECT(st(1, 0, 0, 1) == RF_TRANSPORT_NONE);
    EXPECT(st(1, 1, 1, 1) == RF_TRANSPORT_NONE);

    /* activity */
    EXPECT(act(0, 0, 0, 0, 0) == RF_TRANSPORT_NONE);
    EXPECT(act(1, 0, 0, 0, 0) == RF_TRANSPORT_UART);
    EXPECT(act(0, 1, 1, 0, 0) == RF_TRANSPORT_I2C);
    EXPECT(act(0, 0, 0, 1, 1) == RF_TRANSPORT_SPI);
    /* partial signatures are not enough */
    EXPECT(act(0, 1, 0, 0, 0) == RF_TRANSPORT_NONE);   /* SDA glitch only */
    EXPECT(act(0, 0, 1, 0, 0) == RF_TRANSPORT_NONE);
    EXPECT(act(0, 0, 0, 1, 0) == RF_TRANSPORT_NONE);   /* CS without clocks */
    EXPECT(act(0, 0, 0, 0, 1) == RF_TRANSPORT_NONE);
    /* RX edges together with a clock are not UART (crosstalk / shared harness) */
    EXPECT(act(1, 0, 1, 0, 0) == RF_TRANSPORT_NONE);
    EXPECT(act(1, 0, 0, 0, 1) == RF_TRANSPORT_NONE);
    EXPECT(act(1, 1, 1, 0, 0) == RF_TRANSPORT_I2C);    /* clocked bus wins over RX noise */
    /* two clocked buses in one window: discard */
    EXPECT(act(0, 1, 1, 1, 1) == RF_TRANSPORT_NONE);

    EXPECT(rf_transport_str(RF_TRANSPORT_SPI)[0] == 'S');
    EXPECT(rf_transport_str(RF_TRANSPORT_NONE)[0] == 'n');

    check_boards();

    if (fails) {
        printf("test_host_select: %d failure(s)\n", fails);
        return EXIT_FAILURE;
    }
    printf("test_host_select: all passed\n");
    return EXIT_SUCCESS;
}
